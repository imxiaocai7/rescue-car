from pathlib import Path
import numpy as np
import hbm_runtime

class Session:
    def __init__(self,path):
        self.runtime=hbm_runtime.HB_HBMRuntime(str(path))
        self.model,=self.runtime.model_names
        self.input,=self.runtime.input_names[self.model]
        self.output,=self.runtime.output_names[self.model]
        self.shape=tuple(self.runtime.input_shapes[self.model][self.input])

    def run(self,names,feeds):
        tensor,=feeds.values()
        if tensor.shape!=self.shape:
            raise ValueError((tensor.shape,self.shape))
        result=self.runtime.run({self.model:{self.input:np.ascontiguousarray(tensor,dtype=np.float32)}})
        output=np.asarray(result[self.model][self.output])
        if output.dtype!=np.float32 or not np.isfinite(output).all():
            raise ValueError(str(output.dtype))
        if output.shape == (1,9,2100,1):
            output = output[...,0]
        return [output.copy()]

if __name__=='__main__':
    import sys,time
    name=sys.argv[1]
    session=Session(name+'.bin')
    print(session.shape,session.runtime.output_shapes,flush=True)
    for i in (0,31,63):
        x=np.fromfile(f'{name}_{i:03}.bin',np.float32).reshape(session.shape)
        ref=np.load(f'{name}_{i:03}_reference.npy')
        times=[]
        for _ in range(15):
            start=time.perf_counter()
            y=session.run(None,{'x':x})[0]
            times.append(1000*(time.perf_counter()-start))
        print(i,y.shape,'median ms',np.median(times[2:]))
        assert y.shape==ref.shape
        for a,b in ([(y[:,4:],ref[:,4:]),(y[:,:4],ref[:,:4])] if name=='items' else list(zip(y[0],ref[0]))):
            print('mean abs',np.abs(a-b).mean(),'max',np.abs(a-b).max(),'cos',np.sum(a*b)/(np.linalg.norm(a)*np.linalg.norm(b)+1e-10))

