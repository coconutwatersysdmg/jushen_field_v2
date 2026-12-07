from .common.engine import detect,batch,cli
def detect_offset(source,weights=None,**kwargs):return detect(source,'offset',weights,**kwargs)
def detect_offsets(source,weights=None,**kwargs):return batch(source,'offset',weights,**kwargs)
if __name__=='__main__':cli('offset')
