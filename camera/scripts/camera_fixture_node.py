#!/usr/bin/env python3
"""Independent camera fixture input and metric BEV; not vehicle-integrated."""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image,CameraInfo
from cv_bridge import CvBridge
from lens_pipeline import Lens,calibration
from ground_bev import GroundBEV
from attitude_geometry import rigid,planar_pose
from directional_tracker import overlay
from scale_pipeline import ScaleProcessor,analyse_scale
from functools import partial
from local_lane_graph import LocalGraph,combine
from maneuver_support import describe
from lane_identity import classify
from tf2_ros import Buffer,TransformListener
from rclpy.time import Time
from rclpy.duration import Duration
import json,time
from rclpy.clock import Clock,ClockType
from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
from frame_watchdog import FrameWatchdog
from std_msgs.msg import String
from rclpy.executors import ExternalShutdownException

class CameraFixture(Node):
    def __init__(self):
        super().__init__('camera_fixture_processing')
        mode=self.declare_parameter('mode','IDEAL').value
        profile=self.declare_parameter('profile','nominal').value
        estimate=self.declare_parameter('estimated_calibration','').value
        if mode not in ('IDEAL','DISTORTED','CALIBRATED'): raise ValueError('unsupported fixture mode')
        if mode=='CALIBRATED' and not estimate: raise ValueError('estimated calibration required')
        if mode=='CALIBRATED' and profile!='nominal': raise ValueError('only nominal estimate currently supported')
        self.polarity=self.declare_parameter('floor_polarity','bright').value
        threads=self.declare_parameter('opencv_threads',1).value
        if threads<1:raise ValueError('opencv_threads must be positive')
        cv2.setNumThreads(threads)
        # Initialize OpenCV's lazy color-conversion tables before accepting images.
        cv2.cvtColor(np.zeros((8,8,3),np.uint8),cv2.COLOR_BGR2LAB)
        self.parallel_scales=self.declare_parameter('parallel_scales',False).value
        self.processor=ScaleProcessor(self.parallel_scales)
        self.compute_backend=self.declare_parameter('compute_backend','cpu').value
        if self.compute_backend not in ('cpu','cuda'):raise ValueError('invalid compute backend')
        self.cuda=None
        if self.compute_backend=='cuda':
            from cuda_projection import CudaProjection
            self.cuda=CudaProjection()
        self.scale_worker=analyse_scale
        self.cuda_cropped_thinning=self.declare_parameter('cuda_cropped_thinning',False).value
        self.cuda_paired_thinning=self.declare_parameter('cuda_paired_thinning',False).value
        self.cuda_topology=self.declare_parameter('cuda_topology',False).value
        if self.cuda_cropped_thinning and not self.cuda_paired_thinning:raise ValueError('cropped thinning requires paired thinning')
        if self.cuda_paired_thinning and not self.cuda_topology:raise ValueError('paired thinning requires cuda_topology')
        if self.cuda_topology:
            if self.cuda is None:raise ValueError('cuda_topology requires compute_backend:=cuda')
            from cuda_topology import CudaThinner
            self.scale_worker=partial(analyse_scale,thinner=CudaThinner(self.cuda.cp,paired=self.cuda_paired_thinning,cropped=self.cuda_cropped_thinning))
        self.detector=None
        self.cuda_overlap=self.declare_parameter('cuda_overlap',False).value
        self.cuda_fused=self.declare_parameter('cuda_fused',False).value
        self.cuda_rolling=self.declare_parameter('cuda_rolling',False).value
        self.cuda_segmentation=self.declare_parameter('cuda_segmentation',False).value
        if self.cuda_segmentation:
            if self.cuda is None:raise ValueError('cuda_segmentation requires compute_backend:=cuda')
            from cuda_segmentation import CudaDetector
            self.detector=CudaDetector(self.cuda.cp,rolling=self.cuda_rolling)
            self.scale_worker=partial(self.scale_worker,detector=self.detector)
        if self.cuda_rolling and self.detector is None:raise ValueError('cuda_rolling requires cuda_segmentation')
        if self.cuda_fused and self.detector is None:raise ValueError('cuda_fused requires cuda_segmentation')
        if self.cuda_overlap and not (self.cuda_fused and self.parallel_scales):raise ValueError('overlap requires fused CUDA and parallel scales')
        self.cuda_tracker=self.declare_parameter('cuda_tracker',False).value
        self.native_tracker=self.declare_parameter('native_tracker',False).value;self.native_tracker_compact=self.declare_parameter('native_tracker_compact',False).value
        if self.native_tracker_compact and not self.native_tracker:raise ValueError('compact tracker requires native_tracker')
        if self.cuda_tracker:
            if self.cuda is None or self.native_tracker:raise ValueError('CUDA tracker requires CUDA and excludes native tracker')
            from cuda_tracker import CudaTracker
            self.scale_worker=partial(self.scale_worker,tracker=CudaTracker(self.cuda.cp))
        if self.native_tracker:
            from native_tracker import NativeTracker
            self.scale_worker=partial(self.scale_worker,tracker=NativeTracker(compact=self.native_tracker_compact))
        self.cuda_components=self.declare_parameter('cuda_components',False).value
        self.cuda_component_batch=self.declare_parameter('cuda_component_batch',False).value
        if self.cuda_component_batch and not self.cuda_components:raise ValueError('batch requires cuda_components')
        if self.cuda_components:
            if not self.cuda_fused:raise ValueError('cuda_components requires fused CUDA')
            from cuda_components import CudaComponents
            self.scale_worker=partial(self.scale_worker,finisher=CudaComponents(self.cuda.cp,batched=self.cuda_component_batch).finish)
        self.debug_images=self.declare_parameter('debug_images',True).value
        self.debug_details=self.declare_parameter('debug_details',True).value
        self.mode=mode;self.size,self.K,self.D=calibration(profile)
        self.lens=None if mode=='IDEAL' else Lens(profile,estimate or None)
        if self.lens is not None and mode=='CALIBRATED': self.K=self.lens.K
        self.graph=LocalGraph();self.pose_mode=self.declare_parameter('pose_mode','fixture_static').value
        if self.pose_mode not in ('fixture_static','odom_tf'):raise ValueError('invalid pose mode')
        self.ground_frame=self.declare_parameter('ground_frame','camera_ground_projection').value
        self.optical_frame=self.declare_parameter('optical_frame','camera_optical_frame').value
        self.image_frame=self.declare_parameter('image_frame',self.optical_frame).value
        self.pose_status=self.create_publisher(String,'camera/debug/pose_status',qos_profile_sensor_data)
        self.last_projection=None
        self.tf_buffer=Buffer();self.tf_listener=TransformListener(self.tf_buffer,self)
        self.maneuver_pub=self.create_publisher(String,'camera/debug/maneuver_geometry',qos_profile_sensor_data)
        self.graph_pub=self.create_publisher(String,'camera/debug/local_lane_graph',qos_profile_sensor_data)
        self.bridge=CvBridge();self.last_stamp=None;self.wide_stamp=None
        self.valid=np.full(self.size[::-1],255,np.uint8)
        height=self.declare_parameter('height_m',.28).value
        pitch=self.declare_parameter('pitch_deg',35.).value
        self.height=height;self.pitch=pitch
        self.near=GroundBEV(self.K,self.size,height,pitch,1.,.8,.0025)
        self.wide=GroundBEV(self.K,self.size,height,pitch,3.,1.5,.005)
        names=['image_raw','image_rect','rect_valid_mask','debug/near_bev','debug/near_valid','debug/wide_bev','debug/wide_valid']
        names += ['debug/'+scale+'_'+kind for scale in ('near','wide') for kind in ('center_raw','yellow_raw','center','yellow')]
        names += ['debug/'+scale+'_paths' for scale in ('near','wide')]
        self.topology=self.create_publisher(String,'camera/debug/topology_candidates',qos_profile_sensor_data)
        self.recovery=self.create_publisher(String,'camera/debug/recovery_hypotheses',qos_profile_sensor_data)
        self.geometry=self.create_publisher(String,'camera/debug/curve_geometry',qos_profile_sensor_data)
        self.paths=self.create_publisher(String,'camera/debug/path_candidates',qos_profile_sensor_data)
        self.quality=self.create_publisher(String,'camera/debug/stripe_quality',qos_profile_sensor_data)
        self.pub={n:self.create_publisher(Image,'camera/'+n,qos_profile_sensor_data) for n in names}
        self.info=self.create_publisher(CameraInfo,'camera/camera_info',qos_profile_sensor_data)
        self.rectinfo=self.create_publisher(CameraInfo,'camera/camera_info_rect',qos_profile_sensor_data)
        self.watch=FrameWatchdog(self.declare_parameter('max_image_age_ms',150.).value,
                                 self.declare_parameter('image_timeout_ms',150.).value,
                                 self.declare_parameter('future_tolerance_ms',5.).value)
        self.status_pub=self.create_publisher(String,'camera/status',qos_profile_sensor_data)
        self.timing_pub=self.create_publisher(String,'camera/debug/frame_timing',qos_profile_sensor_data)
        self.timing=None
        input_qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT,durability=DurabilityPolicy.VOLATILE)
        self.sub=self.create_subscription(Image,'camera/sim_ideal',self.frame,input_qos)
        self.steady_clock=Clock(clock_type=ClockType.STEADY_TIME)
        self.watch_timer=self.create_timer(.05,self.watch_tick,clock=self.steady_clock)
    def now_pair(self):
        return self.get_clock().now().nanoseconds,time.monotonic_ns()
    def publish_status(self):
        now,wall=self.now_pair()
        m=String();m.data=json.dumps(self.watch.report(now,wall),allow_nan=False);self.status_pub.publish(m)
    def watch_tick(self):
        now,wall=self.now_pair();prior=self.watch.state
        state=self.watch.poll(now,wall)
        if state!=prior and state!='FRAME_PROCESSED':
            self.invalidate(now,state)
        elif state not in ('FRAME_PROCESSED','WAITING_IMAGE'):
            self.publish_invalid(now,state)
        self.publish_status()
    def send(self,name,im,enc,header):
        if not self.debug_images:return
        msg=self.bridge.cv2_to_imgmsg(im,encoding=enc);msg.header=header;self.pub[name].publish(msg)
    def publish_scale(self,data,header):
        scale=data['scale'];im=data['im'];result=data['result'];paths=data['paths']
        self.send('debug/'+scale+'_bev',im,'bgr8',header)
        self.send('debug/'+scale+'_valid',data['valid'],'mono8',header)
        for key in ('center_raw','yellow_raw','center','yellow'):
            self.send('debug/'+scale+'_'+key,result[key],'mono8',header)
        if self.debug_images:
            res=self.near.resolution if scale=='near' else self.wide.resolution
            self.send('debug/'+scale+'_paths',overlay(im,paths['paths'],res),'bgr8',header)
        if self.debug_details:
            base=dict(scale=scale,stamp_sec=header.stamp.sec,stamp_nanosec=header.stamp.nanosec)
            q=String();q.data=json.dumps(dict(result['quality'],**base));self.quality.publish(q)
            for pub,value in ((self.paths,paths),(self.topology,data['top']),
                              (self.recovery,data['recovery']),(self.geometry,dict(paths=data['white'],boundaries=data['yellow']))):
                m=String();m.data=json.dumps(dict(value,**base,coordinate_origin='camera_ground_projection'),allow_nan=False);pub.publish(m)
    def snapshot(self,header,stamp):
        if self.pose_mode=='fixture_static':return (0.,0.,0.),'fixture_static'
        if stamp<=0 or header.frame_id!=self.image_frame:
            raise ValueError('missing measurement stamp or unexpected image frame')
        tm=Time.from_msg(header.stamp)
        def lookup(target,source):
            tr=self.tf_buffer.lookup_transform(target,source,tm,timeout=Duration(seconds=0.)).transform
            q=tr.rotation;t=tr.translation
            return rigid([q.x,q.y,q.z,q.w],[t.x,t.y,t.z])
        # Both lookups use the same nonzero image measurement time.
        R,t=lookup('odom',self.ground_frame)
        pose=planar_pose(R,t)
        optical=lookup(self.optical_frame,self.ground_frame)
        key=np.r_[optical[0].ravel(),optical[1]]
        if self.last_projection is None or not np.array_equal(key,self.last_projection):
            near=GroundBEV(self.K,self.size,self.height,self.pitch,1.,.8,.0025,optical_from_ground=optical)
            wide=GroundBEV(self.K,self.size,self.height,self.pitch,3.,1.5,.005,optical_from_ground=optical)
            self.near,self.wide=near,wide;self.last_projection=key.copy()
        return pose,'odom'
    def invalidate(self,stamp,reason):
        self.watch.fail(reason)
        self.graph.reset();self.wide_stamp=None;self.last_projection=None
        self.publish_invalid(stamp,reason)
        self.publish_status()
    def publish_invalid(self,stamp,reason):
        report=self.graph.empty(stamp,'POSE_OR_FRAME_INVALID')
        report.update(reason=reason,diagnostic_only=True)
        m=String();m.data=json.dumps(report);self.graph_pub.publish(m)
        d=describe(report,None,[],stamp)
        m=String();m.data=json.dumps(d);self.maneuver_pub.publish(m)
        m=String();m.data=json.dumps(dict(stamp_ns=stamp,state='INVALID',reason=reason));self.pose_status.publish(m)
    def publish_graph(self,stamp,header,near,wide,top,pose,frame):
        obs,links=combine(near,wide)
        report=self.graph.update(stamp,obs,pose,frame)
        report.update(near_wide_links=links,topology_state=top['state'],junction_candidates=top['center']['junctions'],junction_coordinate_origin='camera_ground_projection',sequence=stamp,path_version=self.graph.epoch,diagnostic_only=True)
        identity=classify(report,pose,top['center']['junctions'],stamp)
        report['lane_identity']=identity
        d=describe(report,pose,top['center']['junctions'],stamp)
        d['lane_identity']=identity
        # Freshness is checked after computation and serialization, not only on receipt.
        report['valid_until_ns']=stamp+self.watch.age;d['valid_until_ns']=stamp+self.watch.age
        graph_msg=String();graph_msg.data=json.dumps(report,allow_nan=False)
        maneuver_msg=String();maneuver_msg.data=json.dumps(d,allow_nan=False)
        now,wall=self.now_pair();reason=self.watch.finish(stamp,now,wall)
        if reason:
            self.invalidate(stamp,reason);return
        self.graph_pub.publish(graph_msg);self.maneuver_pub.publish(maneuver_msg)
        self.publish_status()
    def camera_info(self,header,D):
        c=CameraInfo();c.header=header;c.width,c.height=self.size;c.distortion_model='plumb_bob'
        c.d=np.asarray(D).ravel().tolist();c.k=self.K.ravel().tolist()
        c.r=np.eye(3).ravel().tolist();c.p=np.column_stack((self.K,np.zeros(3))).ravel().tolist()
        return c
    def frame(self,msg):
        stamp=msg.header.stamp.sec*1000000000+msg.header.stamp.nanosec
        now,wall=self.now_pair();reason=self.watch.begin(stamp,now,wall)
        if reason:
            self.invalidate(stamp,reason);return
        self.last_stamp=stamp
        self.timing=dict(stamp_ns=stamp,receive_age_ms=(now-stamp)/1e6)
        started=time.perf_counter()
        try:
            im=self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
            if im.shape[:2]!=self.size[::-1]: raise ValueError('resolution mismatch')
            raw=None
            if self.cuda is None or self.mode=='DISTORTED':
                raw=im if self.lens is None else self.lens.inject(im)
                self.send('image_raw',raw,'bgr8',msg.header)
            self.info.publish(self.camera_info(msg.header,np.zeros(5) if self.lens is None else self.lens.D))
            if self.mode=='DISTORTED':
                self.invalidate(stamp,'DISTORTED_DIAGNOSTIC_ONLY');return
            rect=None if self.cuda is not None else (raw if self.lens is None else self.lens.rectify(raw))
            valid=self.valid if self.lens is None else self.lens.rect_valid
            if self.cuda is None:self.send('image_rect',rect,'bgr8',msg.header)
            self.send('rect_valid_mask',valid,'mono8',msg.header)
            self.rectinfo.publish(self.camera_info(msg.header,np.zeros(5)))
            pose,frame=self.snapshot(msg.header,stamp)
            self.timing['prepare_ms']=(time.perf_counter()-started)*1000
            status=String();status.data=json.dumps(dict(stamp_ns=stamp,state='FIXTURE_STATIC' if frame=='fixture_static' else 'MEASURED_TF',frame=frame));self.pose_status.publish(status)
            due=self.wide_stamp is None or stamp-self.wide_stamp>=33000000
            t0=time.perf_counter()
            near_bev=self.near;wide_bev=self.wide if due else None
            if self.cuda_overlap:
                outputs,raw,rect,projection_ms=self.processor.run_projected(
                    self.cuda.frame,im,self.lens,valid,near_bev,wide_bev,self.debug_images,
                    self.detector,self.polarity,self.scale_worker)
                self.timing['cuda_projection_ms']=projection_ms
            else:
                if self.cuda is not None:
                    near_bev,wide_bev,raw,rect=self.cuda.frame(im,self.lens,valid,near_bev,wide_bev,self.debug_images,detector=self.detector if self.cuda_fused else None,polarity=self.polarity)
                    self.timing['cuda_projection_ms']=(time.perf_counter()-t0)*1000
                outputs=self.processor.run(near_bev,wide_bev,rect,valid,self.polarity,worker=self.scale_worker)
            if self.cuda is not None:
                self.send('image_raw',raw,'bgr8',msg.header);self.send('image_rect',rect,'bgr8',msg.header)
            self.timing['cuda_overlap']=self.cuda_overlap
            self.timing['cuda_components']=self.cuda_components
            self.timing['cuda_topology']=self.cuda_topology
            self.timing['cuda_paired_thinning']=self.cuda_paired_thinning
            self.timing['cuda_cropped_thinning']=self.cuda_cropped_thinning
            self.timing['cuda_segmentation']=self.cuda_segmentation
            self.timing['cuda_fused']=self.cuda_fused
            self.timing['cuda_rolling']=self.cuda_rolling
            self.timing['native_tracker']=self.native_tracker;self.timing['native_tracker_compact']=self.native_tracker_compact
            self.timing['cuda_tracker']=self.cuda_tracker
            self.timing['compute_backend']=self.compute_backend
            self.timing['scale_wall_ms']=(time.perf_counter()-t0)*1000
            self.timing['parallel_scales']=self.parallel_scales
            self.timing['wide_ms']=0.
            for data in outputs:
                self.timing.update(data['timing'])
                self.publish_scale(data,msg.header)
            near=outputs[0]['observations'];top=outputs[0]['top'];wide=[]
            if due:
                wide=outputs[1]['observations'];wide_top=outputs[1]['top']
                if wide_top['state']=='TRANSITION_SUSPECTED':top=wide_top
                self.wide_stamp=stamp
            t0=time.perf_counter()
            self.publish_graph(stamp,msg.header,near,wide,top,pose,frame)
            self.timing['graph_ms']=(time.perf_counter()-t0)*1000
        except Exception as e:
            self.invalidate(stamp,str(e));self.get_logger().error(str(e))
        finally:
            self.timing.update(total_ms=(time.perf_counter()-started)*1000,state=self.watch.state)
            m=String();m.data=json.dumps(self.timing,allow_nan=False);self.timing_pub.publish(m)

def main():
    rclpy.init();n=CameraFixture()
    try:rclpy.spin(n)
    except (KeyboardInterrupt,ExternalShutdownException):pass
    finally:
        n.processor.close()
        n.destroy_node()
        if rclpy.ok():rclpy.shutdown()
if __name__=='__main__':main()
