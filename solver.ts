import { FACES, axisCube, inverse, turns, undoFaces, type Cubie } from './geometry.ts';
import { readFileSync } from 'node:fs';

interface KernelExports {
  memory: WebAssembly.Memory;
  pointer(kind: number): number;
  initialize(): number;
  probe(): number;
  joint_bound(twist: number, flip: number, slice: number): number;
  phase2_corner_edge_bound(permutation: number, upper: number): number;
  phase2_coupled_bound(permutation: number, edges: number): number;
}
const BASE_WORK = 8000000;
const PREMOVE_WORK = 250000;
const PREMOVES = [3,5,6,8,12,14,15,17].map(m => [m]);
const PEELS = [1,3,5];
const forwardFaces=undoFaces.map(undo=>{
  const forward=new Uint8Array(6);
  for(let i=0;i<6;i++)forward[undo[i]]=i;
  return forward;
});

export class Solver {
  kernel: KernelExports;
  input: Uint8Array;
  options: Uint32Array;
  output: Uint8Array;
  peelSuffix: Uint8Array;
  best: number[] = [];

  constructor() {
    const module = new WebAssembly.Module(readFileSync(new URL('./kernel.wasm',import.meta.url)));
    this.kernel = new WebAssembly.Instance(module).exports as unknown as KernelExports;
    const memory = this.kernel.memory.buffer;
    const packed = new Uint8Array(memory,this.kernel.pointer(0),18*40);
    for(let m=0;m<18;m++){
      packed.set(turns[m].cp,m*40);packed.set(turns[m].co,m*40+8);
      packed.set(turns[m].ep,m*40+16);packed.set(turns[m].eo,m*40+28);
    }
    this.input = new Uint8Array(memory,this.kernel.pointer(1),40);
    this.options = new Uint32Array(memory,this.kernel.pointer(2),11);
    this.output = new Uint8Array(memory,this.kernel.pointer(3),64);
    this.peelSuffix = new Uint8Array(memory,this.kernel.pointer(46),5);
    const error = this.kernel.initialize();
    if(error !== 0) throw new Error('Native table initialization failed: '+error);
  }

  setRoot(cube: Cubie) {
    this.input.set(cube.cp,0);this.input.set(cube.co,8);
    this.input.set(cube.ep,16);this.input.set(cube.eo,28);
  }

  probe(first: boolean, bound: number, work: number, depth: number, phase2: number, leaf: number, minimum: number, premoves: readonly number[]): number[] | null {
    const o=this.options;
    o[0]=first?1:0;o[1]=work;o[2]=bound;o[3]=depth;o[4]=phase2;o[5]=leaf;o[6]=premoves.length;
    o[7]=premoves[0]??0;o[8]=premoves[1]??0;o[9]=premoves[2]??0;
    o[10]=minimum;
    const length=this.kernel.probe();
    if(length<0)return null;
    return Array.from(this.output.subarray(0,length));
  }

  peel(peeled: number, axis: number, inverted: boolean): number[] | null {
    // An inverse view's tail comes from the original word's head.
    for(let i=0;i<peeled;i++){
      const m=this.best[inverted?peeled-1-i:this.best.length-peeled+i];
      this.peelSuffix[i]=forwardFaces[axis][(m/3)|0]*3+(inverted?2-m%3:m%3);
    }
    const bound=this.best.length-peeled,o=this.options;
    o[0]=2;o[1]=PREMOVE_WORK;o[2]=this.best.length;o[3]=Math.min(13,bound-1);o[4]=Math.min(12,bound-1);
    o[5]=1500;o[6]=peeled;o[10]=0;
    const length=this.kernel.probe();
    if(length<0)return null;
    return Array.from(this.output.subarray(0,length));
  }


  retain(moves: number[], axis: number, inverted: boolean) {
    if(inverted){moves.reverse();for(let i=0;i<moves.length;i++)moves[i]=((moves[i]/3)|0)*3+2-moves[i]%3;}
    const undo=undoFaces[axis];
    for(let i=0;i<moves.length;i++)moves[i]=undo[(moves[i]/3)|0]*3+moves[i]%3;
    this.best=moves;
  }

  solve(facelets: string): string {
    const roots=[0,1,2].map(axis=>axisCube(facelets,axis));
    this.setRoot(roots[0]);
    let initial=this.probe(true,32,1000000,12,18,0,0,[]);
    // A zero work limit means complete deterministic search, not a timed cutoff.
    if(initial===null)initial=this.probe(true,32,0,12,18,0,0,[]);
    if(initial===null)throw new Error('No phase-two solution for a valid cube');
    this.best=initial;
    if(this.best.length>14){
      const inverseRoots=roots.map(inverse);
      for(let axis=0;axis<3&&this.best.length>14;axis++)for(let inv=0;inv<2&&this.best.length>14;inv++){
        this.setRoot(inv===0?roots[axis]:inverseRoots[axis]);
        const result=this.probe(false,this.best.length,BASE_WORK,13,12,1500,0,[]);
        if(result!==null)this.retain(result,axis,inv===1);
      }
      for(let axis=0;axis<3&&this.best.length>14;axis++)for(let inv=0;inv<2&&this.best.length>14;inv++){
        this.setRoot(inv===0?roots[axis]:inverseRoots[axis]);
        for(const pre of PREMOVES){
          const result=this.probe(false,this.best.length,PREMOVE_WORK,12,12,1500,0,pre);
          if(result!==null)this.retain(result,axis,inv===1);
          if(this.best.length<=14)break;
        }
      }
      for(let axis=0;axis<3&&this.best.length>14;axis++)for(let inv=0;inv<2&&this.best.length>14;inv++){
        this.setRoot(inv===0?roots[axis]:inverseRoots[axis]);
        for(const peeled of PEELS){
          const result=this.peel(peeled,axis,inv===1);
          if(result!==null)this.retain(result,axis,inv===1);
          if(this.best.length<=14)break;
        }
      }
    }
    return this.best.map(m=>FACES[(m/3)|0]+['','2',"'"][m%3]).join(' ');
  }
}
