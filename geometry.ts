// Own sticker geometry. Corner indices use D/X-/Z- bits; slice edges use X-/Z- bits.
export interface Cubie {
  cp: Uint8Array;
  co: Uint8Array;
  ep: Uint8Array;
  eo: Uint8Array;
}
export const FACES = 'URFDLB';
const normals = [[0,1,0],[1,0,0],[0,0,1],[0,-1,0],[-1,0,0],[0,0,-1]];
const dot = (a: number[], b: number[]) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const vectorKey = (p: number[], n: number[]) => p.join(',')+'/'+n.join(',');
const stickers: {p:number[];n:number[]}[] = [];
const indices = new Map<string,number>();
for(let f=0;f<6;f++)for(let r=0;r<3;r++)for(let c=0;c<3;c++){
  const x=c-1,y=1-r;
  const p=[[x,1,-y],[1,y,-x],[x,y,1],[x,-1,y],[-1,y,x],[-x,y,-1]][f];
  indices.set(vectorKey(p,normals[f]),stickers.length);
  stickers.push({p,n:normals[f]});
}
const at = (p: number[], n: number[]) => indices.get(vectorKey(p,n))!;
const corners: number[][] = [],edges: number[][] = [];
for(const y of [1,-1])for(const x of [1,-1])for(const z of [1,-1]){
  const p=[x,y,z],ny=[0,y,0],nx=[x,0,0],nz=[0,0,z];
  corners.push((x*y*z===1?[ny,nx,nz]:[ny,nz,nx]).map(n=>at(p,n)));
}
for(const y of [1,-1])for(const p of [[1,y,0],[0,y,1],[-1,y,0],[0,y,-1]]){
  edges.push([at(p,[0,y,0]),at(p,[p[0],0,p[2]])]);
}
for(const x of [1,-1])for(const z of [1,-1]){
  const p=[x,0,z];edges.push([at(p,[0,0,z]),at(p,[x,0,0])]);
}
const cornerByMask=new Int8Array(64).fill(-1),edgeByMask=new Int8Array(64).fill(-1);
for(let i=0;i<8;i++)cornerByMask[corners[i].reduce((m,j)=>m|(1<<((j/9)|0)),0)]=i;
for(let i=0;i<12;i++)edgeByMask[edges[i].reduce((m,j)=>m|(1<<((j/9)|0)),0)]=i;

export function decode(s: string): Cubie {
  const cp=new Uint8Array(8),co=new Uint8Array(8),ep=new Uint8Array(12),eo=new Uint8Array(12);
  for(let i=0;i<8;i++){
    let mask=0;
    for(let j=0;j<3;j++){
      const f=FACES.indexOf(s[corners[i][j]]);mask|=1<<f;if(f===0||f===3)co[i]=j;
    }
    cp[i]=cornerByMask[mask];
  }
  for(let i=0;i<12;i++){
    const a=FACES.indexOf(s[edges[i][0]]),b=FACES.indexOf(s[edges[i][1]]);
    ep[i]=edgeByMask[(1<<a)|(1<<b)];eo[i]=a===((edges[ep[i]][0]/9)|0)?0:1;
  }
  return {cp,co,ep,eo};
}
function clockwise(v: number[], n: number[]){
  const q=dot(v,n);
  return [q*n[0]-n[1]*v[2]+n[2]*v[1],q*n[1]-n[2]*v[0]+n[0]*v[2],q*n[2]-n[0]*v[1]+n[1]*v[0]];
}
const solved=[...FACES].map(f=>f.repeat(9)).join('');
export const turns: Cubie[]=[];
for(let f=0;f<6;f++){
  const permutation=new Uint8Array(54),n=normals[f];
  for(let from=0;from<54;from++){
    const s=stickers[from],to=dot(s.p,n)===1?at(clockwise(s.p,n),clockwise(s.n,n)):from;
    permutation[to]=from;
  }
  let state=solved;
  for(let p=0;p<3;p++){state=Array.from(permutation,i=>state[i]).join('');turns.push(decode(state));}
}
export function inverse(c: Cubie): Cubie {
  const cp=new Uint8Array(8),co=new Uint8Array(8),ep=new Uint8Array(12),eo=new Uint8Array(12);
  for(let i=0;i<8;i++){cp[c.cp[i]]=i;co[c.cp[i]]=(3-c.co[i])%3;}
  for(let i=0;i<12;i++){ep[c.ep[i]]=i;eo[c.ep[i]]=c.eo[i];}
  return {cp,co,ep,eo};
}
export function transform(s: string, rotate: (v:number[])=>number[]): string {
  const colours=normals.map(n=>normals.findIndex(q=>dot(q,rotate(n))===1));
  const out=new Array<string>(54);
  for(let i=0;i<54;i++){
    const p=stickers[i];out[at(rotate(p.p),rotate(p.n))]=FACES[colours[FACES.indexOf(s[i])]];
  }
  return out.join('');
}
const rotations=[(v:number[])=>v,(v:number[])=>[v[0],v[2],-v[1]],(v:number[])=>[v[1],-v[0],v[2]]];
export const undoFaces=rotations.map(rotate=>{
  const undo=new Uint8Array(6);
  for(let i=0;i<6;i++)undo[normals.findIndex(n=>dot(n,rotate(normals[i]))===1)]=i;
  return undo;
});
export function axisCube(s: string, axis: number): Cubie {
  return decode(axis===0?s:transform(s,rotations[axis]));
}
