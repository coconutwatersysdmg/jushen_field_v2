from .common.engine import detect,batch,cli
def detect_center(source,weights=None,**kwargs):return detect(source,'center',weights,**kwargs)
def detect_centers(source,weights=None,**kwargs):return batch(source,'center',weights,**kwargs)
if __name__=='__main__':cli('center')
