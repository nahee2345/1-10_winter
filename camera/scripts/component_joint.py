"""Frame-local joint color thickness batch; each component keeps its own limit."""
from stripe_detector import component_footprints,render_components,finish
import numpy as np
from component_packing import paired_labels

def finish_joint(raw_center,raw_edge,gray8,good,resolution,labeler,mixed,decision=None):
    masks=(raw_center,raw_edge);widths=(.03,.05)
    labels=paired_labels(*masks,labeler)
    groups=[component_footprints(m,resolution,w,labeler=lambda _,data=data:data)
            for m,w,data in zip(masks,widths,labels)]
    footprints=[p[-1] for group in groups for p in group]
    thresholds=[w*2.1/(2*resolution) for group,w in zip(groups,widths) for _ in group]
    split=len(groups[0])
    if decision is None:
        values=mixed(footprints,thresholds) if footprints else []
        if len(values)!=len(footprints):raise RuntimeError('joint thickness result count mismatch')
        center=render_components(masks[0],groups[0],values[:split],resolution,widths[0])
        yellow=render_components(masks[1],groups[1],values[split:],resolution,widths[1])
    else:
        accepted=decision(footprints,[w for g,w in zip(groups,widths) for _ in g],resolution)
        if len(accepted)!=len(footprints):raise RuntimeError('joint decision count mismatch')
        def render(mask,group,flags):
            out=np.zeros_like(mask)
            for (x,y,w,h,region,_),keep in zip(group,flags):
                if keep:out[y:y+h,x:x+w][region.astype(bool)]=255
            return out
        center=render(masks[0],groups[0],accepted[:split])
        yellow=render(masks[1],groups[1],accepted[split:])
    def filtered(mask,res,width):
        return center if width==.03 else yellow
    return finish(raw_center,raw_edge,gray8,good,resolution,component_filter=filtered)
