"""Explicit opt-in component backend parameters for the camera node."""
from functools import partial

def configure_components(node):
    node.cuda_components=node.declare_parameter('cuda_components',False).value
    node.cuda_component_batch=node.declare_parameter('cuda_component_batch',False).value
    node.cuda_component_paired=node.declare_parameter('cuda_component_paired',False).value
    node.cuda_component_joint=node.declare_parameter('cuda_component_joint',False).value
    node.cuda_component_rank=node.declare_parameter('cuda_component_rank',False).value
    if node.cuda_component_rank and not node.cuda_component_joint:raise ValueError('rank decisions require joint components')
    if node.cuda_component_joint and not (node.cuda_component_batch and node.cuda_component_paired):
        raise ValueError('joint thickness requires batched and paired components')
    if (node.cuda_component_batch or node.cuda_component_paired) and not node.cuda_components:
        raise ValueError('component optimizations require cuda_components')
    if node.cuda_components:
        if not node.cuda_fused:raise ValueError('cuda_components requires fused CUDA')
        from cuda_components import CudaComponents
        backend=CudaComponents(node.cuda.cp,batched=node.cuda_component_batch,paired=node.cuda_component_paired,joint=node.cuda_component_joint,rank_only=node.cuda_component_rank)
        node.scale_worker=partial(node.scale_worker,finisher=backend.finish)
