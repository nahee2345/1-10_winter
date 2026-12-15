"""ROS live transport smoke probe. Never synthesizes camera images."""
import json,sys,time
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock

class Probe(Node):
    def __init__(self,root):
        super().__init__("camera_ci_probe")
        self.root=root;self.start=time.monotonic();self.images=[];self.status=[];self.graph=[];self.maneuver=[];self.clocks=[];self.timings=[]
        self.create_subscription(Image,"/camera/sim_ideal",self.image,qos_profile_sensor_data)
        self.create_subscription(String,"/camera/status",lambda m:self.record(self.status,m),qos_profile_sensor_data)
        self.create_subscription(String,"/camera/debug/local_lane_graph",lambda m:self.record(self.graph,m),qos_profile_sensor_data)
        self.create_subscription(String,"/camera/debug/maneuver_geometry",lambda m:self.record(self.maneuver,m),qos_profile_sensor_data)
        self.create_subscription(String,"/camera/debug/frame_timing",lambda m:self.record(self.timings,m),qos_profile_sensor_data)
        self.create_subscription(Clock,"/clock",lambda m:self.clocks.append(dict(wall=self.wall(),stamp_ns=self.ns(m.clock))),qos_profile_sensor_data)
    def ns(self,t):return t.sec*1_000_000_000+t.nanosec
    def wall(self):return time.monotonic()-self.start
    def image(self,m):
        if not self.images:
            self.input_endpoints=[dict(node=e.node_name,namespace=e.node_namespace,reliability=str(e.qos_profile.reliability),durability=str(e.qos_profile.durability),depth=e.qos_profile.depth) for e in self.get_publishers_info_by_topic("/camera/sim_ideal")]
        self.images.append(dict(wall=self.wall(),stamp_ns=self.ns(m.header.stamp),width=m.width,height=m.height,encoding=m.encoding,bytes=len(m.data)))
        if len(self.images)>=5:(self.root/"ready").touch()
    def record(self,dest,m):
        obj=json.loads(m.data);dest.append(dict(wall=self.wall(),**obj))
    def evaluate(self):
        stop=json.loads((self.root/"stop.json").read_text())["monotonic"]
        stop_rel=stop-self.start
        active=[s for s in self.status if s["wall"]<=stop_rel and s["state"]=="FRAME_PROCESSED"]
        graph={g["stamp_ns"]:g for g in self.graph if g.get("state")=="OBSERVATION_GRAPH"}
        maneuvers={g["stamp_ns"]:g for g in self.maneuver if g.get("state")=="GEOMETRY_ONLY"}
        received={i["stamp_ns"] for i in self.images}
        # Subscriber can miss individual best-effort input messages, report this
        # separately; require at least one directly matched input/output/status.
        matched=[s for s in active if s["stamp_ns"] in graph and s["stamp_ns"] in maneuvers and s["stamp_ns"] in received]
        valid=[s for s in matched if 0<=s["measurement_age_ns"]<=150_000_000 and
               s["valid_until_ns"]==s["stamp_ns"]+150_000_000 and
               graph[s["stamp_ns"]]["valid_until_ns"]==s["valid_until_ns"] and
               maneuvers[s["stamp_ns"]]["valid_until_ns"]==s["valid_until_ns"] and
               any(n["kind"]=="WHITE" and n["state"]=="OBSERVED_CANDIDATE" for n in graph[s["stamp_ns"]]["nodes"])]
        timeouts=[s for s in self.status if s["wall"]>=stop_rel and s["state"]=="IMAGE_TIMEOUT" and s["stamp_ns"] is None]
        invalid=[g for g in self.graph if g["wall"]>=stop_rel and g.get("state")=="POSE_OR_FRAME_INVALID" and not g.get("nodes")]
        checks=dict(actual_rgb=len(self.images)>=5 and all(i["width"]==1920 and i["height"]==1200 and i["bytes"]>=1920*1200*3 and i["encoding"].lower() in ("rgb8","bgr8") for i in self.images),
            advancing_clock=len({c['stamp_ns'] for c in self.clocks})>=3,
            clock_advances_after_image_stop=len({c['stamp_ns'] for c in self.clocks if c['wall']>=stop_rel})>=3,valid_matched_output=bool(valid),timeout_status=bool(timeouts),empty_graph_after_stop=bool(invalid))
        endpoints=[dict(node=e.node_name,namespace=e.node_namespace,reliability=str(e.qos_profile.reliability),durability=str(e.qos_profile.durability),depth=e.qos_profile.depth) for e in self.get_publishers_info_by_topic("/camera/sim_ideal")]
        summary=dict(checks=checks,image_publishers_at_evaluation=endpoints,image_publishers_on_first_image=getattr(self,"input_endpoints",[]),received_images=len(self.images),unique_valid_matched_stamps=len({s["stamp_ns"] for s in valid}),
            status_counts={state:sum(s["state"]==state for s in self.status) for state in sorted({s["state"] for s in self.status})},
            frame_timings=self.timings,active_receive_window_s=stop_rel,first_timeout_after_stop_s=min((s["wall"]-stop_rel for s in timeouts),default=None))
        (self.root/"ros_summary.json").write_text(json.dumps(summary,indent=2))
        print(json.dumps(summary,indent=2),flush=True)
        return all(checks.values())
    def save(self):
        (self.root/"ros_observations.json").write_text(json.dumps(dict(images=self.images,status=self.status,graph=self.graph,maneuver=self.maneuver,clocks=self.clocks,timings=self.timings),allow_nan=False))
def main():
    root=Path(sys.argv[1]);rclpy.init();n=Probe(root)
    ok=False
    try:
        while time.monotonic()-n.start<100:
            rclpy.spin_once(n,timeout_sec=.1)
            if (root/"stop.json").exists() and time.monotonic()-json.loads((root/"stop.json").read_text())["monotonic"]>=4:
                ok=n.evaluate();break
    finally:n.save();n.destroy_node();rclpy.shutdown()
    raise SystemExit(0 if ok else 1)
if __name__=="__main__":main()
