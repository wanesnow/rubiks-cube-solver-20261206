/* Original solver kernel written for this build. All tables derive from the supplied geometric turns. */
typedef unsigned char U8;
typedef unsigned short U16;
typedef unsigned int U32;
#define EXPORT(name) __attribute__((export_name(name)))
#define INLINE static __attribute__((always_inline)) inline
#define T 2187
#define F 2048
#define S 495
#define P 40320
#define STRIDE (F*S)
#define CLASSES 168
#define JOINT_BYTES (CLASSES*STRIDE/2)
#define JOINT_CAP 9
#define QUEUE_CAP (T*F)

static const U8 phase_moves[10]={0,1,2,4,7,9,10,11,13,16};
static const U32 factorial[9]={1,1,2,6,24,120,720,5040,40320};
static U8 moves[18][40], input[40], output[64], is_phase2[18],phase_faces[10];
static U32 options[11],stats[8],histogram[10];
static U16 tm[T*18],fm[F*18],sm[S*18],cm[P*18],em[P*10],spm[24*10];
static U16 cc_move[70*10],ec_move[70*10];
static U8 ts[T*S],fs[F*S],tf[T*F],cs[P*24],es[P*24],ce[P*70],ec[P*70];
static U8 cp_lower[P],combination_of[P];
static U16 slice_masks[S],slice_rank[4096];
static U8 small_masks[70],small_rank[256];
static U16 twist_sym[T*16],flip_sym[F*16],slice_sym[S*16],flip_delta[S*16];
static U16 twist_class[T],twist_rep[CLASSES],stabilizer[CLASSES];
static U8 twist_canon[T],corner_maps[16][8],edge_maps[16][12],inverse_sym[16],swap_axes[16];
static U8 joint[JOINT_BYTES];
static U32 queue[QUEUE_CAP];
static U8 root[40],path1[32],path2[32],candidate[64];
static U8 peel_suffix[5];
static int peel_mode,peel_limit;
static int depth1,length2,best_length,first_mode,has_result,unlimited,abort_depth,root_corner;
static U32 total_left,depth_left,leaf_left,leaf_limit,probe_limit,phase1_charge;
static int max_phase2,suffix_length;

void *memset(void *destination,int value,__SIZE_TYPE__ count){U8 *p=(U8*)destination;for(__SIZE_TYPE__ i=0;i<count;i++)p[i]=(U8)value;return destination;}
INLINE int pop(U32 x){return __builtin_popcount(x);}
INLINE int rank_perm(const U8 *p,int n,int base){
  int value=0;U32 seen=0;
  for(int i=0;i<n;i++){int v=p[i]-base;value=value*(n-i)+v-pop(seen&((1u<<v)-1u));seen|=1u<<v;}
  return value;
}
INLINE void unrank_perm(int value,int n,U8 *out){
  U32 available=(1u<<n)-1u;
  for(int i=0;i<n;i++){
    int f=factorial[n-i-1],digit=value/f;value%=f;U32 bits=available;
    while(digit--)bits&=bits-1;
    int position=__builtin_ctz(bits);out[i]=position;available^=1u<<position;
  }
}
INLINE int encode_ori(const U8 *p,int n,int base){int value=0;for(int i=0;i<n;i++)value=value*base+p[i];return value;}
INLINE void decode_ori(int value,int n,int base,U8 *out){
  int sum=0;for(int i=n-2;i>=0;i--){out[i]=value%base;value/=base;sum+=out[i];}out[n-1]=(base-sum%base)%base;
}
INLINE int upper_mask(const U8 *p){int mask=0;for(int i=0;i<8;i++)if(p[i]<4)mask|=1<<i;return small_rank[mask];}
INLINE int slice_coordinate(const U8 *p){int mask=0;for(int i=0;i<12;i++)if(p[i]>=8)mask|=1<<i;return slice_rank[mask];}

static void make_transitions(void){
  U8 a[12],b[12];int count=0;
  for(int mask=4095;mask>=0;mask--)if(pop(mask)==4){slice_rank[mask]=count;slice_masks[count++]=mask;}
  count=0;for(int mask=0;mask<256;mask++)if(pop(mask)==4){small_rank[mask]=count;small_masks[count++]=mask;}
  for(int value=0;value<T;value++){
    decode_ori(value,8,3,a);
    for(int m=0;m<18;m++){for(int i=0;i<8;i++)b[i]=(a[moves[m][i]]+moves[m][8+i])%3;tm[value*18+m]=encode_ori(b,7,3);}
  }
  for(int value=0;value<F;value++){
    decode_ori(value,12,2,a);
    for(int m=0;m<18;m++){for(int i=0;i<12;i++)b[i]=a[moves[m][16+i]]^moves[m][28+i];fm[value*18+m]=encode_ori(b,11,2);}
  }
  for(int value=0;value<S;value++)for(int m=0;m<18;m++){
    int mask=0;for(int i=0;i<12;i++)if(slice_masks[value]&(1<<moves[m][16+i]))mask|=1<<i;sm[value*18+m]=slice_rank[mask];
  }
  for(int value=0;value<P;value++){
    unrank_perm(value,8,a);combination_of[value]=upper_mask(a);
    for(int m=0;m<18;m++){for(int i=0;i<8;i++)b[i]=a[moves[m][i]];cm[value*18+m]=rank_perm(b,8,0);}
    for(int k=0;k<10;k++){int m=phase_moves[k];for(int i=0;i<8;i++)b[i]=a[moves[m][16+i]];em[value*10+k]=rank_perm(b,8,0);}
  }
  for(int value=0;value<24;value++){
    unrank_perm(value,4,a);
    for(int k=0;k<10;k++){int m=phase_moves[k];for(int i=0;i<4;i++)b[i]=a[moves[m][24+i]-8];spm[value*10+k]=rank_perm(b,4,0);}
  }
  for(int value=0;value<70;value++)for(int k=0;k<10;k++){
    int m=phase_moves[k],c=0,e=0;
    for(int i=0;i<8;i++){if(small_masks[value]&(1<<moves[m][i]))c|=1<<i;if(small_masks[value]&(1<<moves[m][16+i]))e|=1<<i;}
    cc_move[value*10+k]=small_rank[c];ec_move[value*10+k]=small_rank[e];
  }
  for(int k=0;k<10;k++){is_phase2[phase_moves[k]]=1;phase_faces[k]=phase_moves[k]/3;}
}

INLINE int pair_distances(const U16 *a,int a_stride,int a_phase,const U16 *b,int b_stride,int b_phase,int a_count,int b_count,int width,U8 *data){
  memset(data,255,(unsigned)a_count*b_count);U32 head=0,tail=1;queue[0]=0;data[0]=0;
  while(head<tail){
    U32 value=queue[head++];int ai=(value/b_count)*a_stride,bi=(value%b_count)*b_stride,depth=data[value]+1;
    for(int k=0;k<width;k++){
      int ka=a_phase?phase_moves[k]:k,kb=b_phase?phase_moves[k]:k;
      U32 next=(U32)a[ai+ka]*b_count+b[bi+kb];
      if(data[next]!=255)continue;
      if(tail==QUEUE_CAP)return 1;
      data[next]=depth;queue[tail++]=next;
    }
  }
  return tail!=(U32)a_count*b_count;
}

static void square_transform(int h,int x,int z,int *nx,int *nz){
  switch(h){case 0:*nx=x;*nz=z;break;case 1:*nx=z;*nz=-x;break;case 2:*nx=-x;*nz=-z;break;case 3:*nx=-z;*nz=x;break;case 4:*nx=x;*nz=-z;break;case 5:*nx=-x;*nz=z;break;case 6:*nx=z;*nz=x;break;default:*nx=-z;*nz=-x;break;}
}
static int make_symmetries(void){
  U8 a[12],b[12];
  for(int s=0;s<16;s++){
    int h=s&7,y_sign=s<8?1:-1;swap_axes[s]=(h==1||h==3||h==6||h==7);
    for(int i=0;i<8;i++){
      int x=(i&2)?-1:1,y=(i&4)?-1:1,z=(i&1)?-1:1,nx,nz;square_transform(h,x,z,&nx,&nz);
      corner_maps[s][i]=(nx<0?2:0)+(y*y_sign<0?4:0)+(nz<0?1:0);
    }
    for(int i=0;i<12;i++){
      int x,y,z,nx,nz;
      if(i<8){int k=i&3;x=k==0?1:k==2?-1:0;z=k==1?1:k==3?-1:0;y=i<4?1:-1;}
      else{x=(i&2)?-1:1;z=(i&1)?-1:1;y=0;}
      square_transform(h,x,z,&nx,&nz);y*=y_sign;
      edge_maps[s][i]=y?((y<0?4:0)+(nx>0?0:nz>0?1:nx<0?2:3)):(8+(nx<0?2:0)+(nz<0?1:0));
    }
  }
  for(int s=0;s<16;s++)for(int q=0;q<16;q++){
    int i=0;for(;i<8;i++)if(corner_maps[q][corner_maps[s][i]]!=i)break;if(i==8){inverse_sym[s]=q;break;}
  }
  for(int value=0;value<T;value++){
    decode_ori(value,8,3,a);
    for(int s=0;s<16;s++){
      int sign=(s<8?1:-1)*((s&7)<4?1:-1);
      for(int i=0;i<8;i++)b[corner_maps[s][i]]=sign==1?a[i]:(3-a[i])%3;
      twist_sym[value*16+s]=encode_ori(b,7,3);
    }
  }
  for(int value=0;value<F;value++){
    decode_ori(value,12,2,a);
    for(int s=0;s<16;s++){for(int i=0;i<12;i++)b[edge_maps[s][i]]=a[i];flip_sym[value*16+s]=encode_ori(b,11,2);}
  }
  for(int value=0;value<S;value++)for(int s=0;s<16;s++){
    int mask=0;
    for(int i=0;i<12;i++){
      if(slice_masks[value]&(1<<i))mask|=1<<edge_maps[s][i];
      b[edge_maps[s][i]]=swap_axes[s]*((i>=8)^((slice_masks[value]>>i)&1));
    }
    slice_sym[value*16+s]=slice_rank[mask];flip_delta[value*16+s]=encode_ori(b,11,2);
  }
  memset(twist_class,255,sizeof(twist_class));int classes=0;
  for(int value=0;value<T;value++){
    if(twist_class[value]!=65535)continue;
    if(classes==CLASSES)return 2;
    int cls=classes++;twist_rep[cls]=value;U16 fixed=0;
    for(int s=0;s<16;s++){
      int image=twist_sym[value*16+s];
      if(image==value)fixed|=1u<<s;
      if(twist_class[image]==65535){twist_class[image]=cls;twist_canon[image]=inverse_sym[s];}
    }
    stabilizer[cls]=fixed;
  }
  stats[2]=classes;return classes!=CLASSES;
}
INLINE int nibble(U32 index){return (joint[index>>1]>>((index&1)*4))&15;}
INLINE void set_nibble(U32 index,int depth){U8 *p=&joint[index>>1];int shift=(index&1)*4;*p=(*p&~(15<<shift))|(depth<<shift);}
INLINE U32 joint_index(int twist,int flip,int slice){
  int s=twist_canon[twist];int f=flip_sym[flip*16+s]^flip_delta[slice*16+s],e=slice_sym[slice*16+s];
  return (U32)twist_class[twist]*STRIDE+(U32)f*S+e;
}
static int make_joint(void){
  memset(joint,JOINT_CAP|(JOINT_CAP<<4),sizeof(joint));memset(histogram,0,sizeof(histogram));
  U32 head=0,tail=1;queue[0]=0;set_nibble(0,0);histogram[0]=1;
  while(head<tail){
    U32 value=queue[head++];int cls=value/STRIDE,rest=value%STRIDE,f=rest/S,e=rest%S,depth=nibble(value)+1;
    int ti=twist_rep[cls]*18,fi=f*18,ei=e*18;
    for(int m=0;m<18;m++){
      int nt=tm[ti+m],nf=fm[fi+m],ne=sm[ei+m],nc=twist_class[nt],sym=twist_canon[nt];
      int cf=flip_sym[nf*16+sym]^flip_delta[ne*16+sym],cex=slice_sym[ne*16+sym];
      U32 base=(U32)nc*STRIDE,index=base+(U32)cf*S+cex;
      if(nibble(index)!=JOINT_CAP)continue;
      set_nibble(index,depth);histogram[depth]++;
      if(depth<8){if(tail==QUEUE_CAP)return 3;queue[tail++]=index;}
      for(U32 bits=stabilizer[nc]&~1u;bits;bits&=bits-1){
        int s=__builtin_ctz(bits);
        int sf=flip_sym[cf*16+s]^flip_delta[cex*16+s],ss=slice_sym[cex*16+s];
        U32 next=base+(U32)sf*S+ss;
        if(nibble(next)!=JOINT_CAP)continue;
        set_nibble(next,depth);histogram[depth]++;
        if(depth<8){if(tail==QUEUE_CAP)return 3;queue[tail++]=next;}
      }
    }
  }
  stats[1]=tail;return 0;
}

#include "p2-coupled.h"
#include "leaf-cache.h"


EXPORT("pointer") U32 pointer(int kind){
  switch(kind){case 0:return (U32)moves;case 1:return (U32)input;case 2:return (U32)options;case 3:return (U32)output;
  case 4:return (U32)tm;case 5:return (U32)fm;case 6:return (U32)sm;case 7:return (U32)cm;case 8:return (U32)em;case 9:return (U32)spm;
  case 10:return (U32)ts;case 11:return (U32)fs;case 12:return (U32)tf;case 13:return (U32)cs;case 14:return (U32)es;case 15:return (U32)ce;
  case 17:return (U32)twist_sym;case 18:return (U32)flip_sym;case 19:return (U32)slice_sym;case 20:return (U32)flip_delta;
  case 21:return (U32)twist_class;case 22:return (U32)twist_canon;case 23:return (U32)twist_rep;case 24:return (U32)stabilizer;
  case 25:return (U32)joint;case 26:return (U32)histogram;case 27:return (U32)combination_of;case 28:return (U32)cp_lower;
  case 39:return (U32)p2_edge_move;case 40:return (U32)p2_stats;case 41:return (U32)p2_histogram;
  case 42:return (U32)p2_upper;case 43:return (U32)p2_lower;case 44:return (U32)p2_down_corner;case 45:return (U32)p2_edge_sym;
  case 46:return (U32)peel_suffix;
  default:return (U32)stats;}
}
EXPORT("initialize") int initialize(void){
  memset(stats,0,sizeof(stats));make_transitions();
  int error=pair_distances(tm,18,0,sm,18,0,T,S,18,ts);if(error)return stats[0]=10;
  error=pair_distances(fm,18,0,sm,18,0,F,S,18,fs);if(error)return stats[0]=11;
  error=pair_distances(tm,18,0,fm,18,0,T,F,18,tf);if(error)return stats[0]=12;
  error=pair_distances(cm,18,1,spm,10,0,P,24,10,cs);if(error)return stats[0]=13;
  error=pair_distances(em,10,0,spm,10,0,P,24,10,es);if(error)return stats[0]=14;
  error=pair_distances(cm,18,1,ec_move,10,0,P,70,10,ce);if(error)return stats[0]=15;
  error=pair_distances(em,10,0,cc_move,10,0,P,70,10,ec);if(error)return stats[0]=16;
  for(int c=0;c<P;c++){int h=255;for(int s=0;s<24;s++)if(cs[c*24+s]<h)h=cs[c*24+s];cp_lower[c]=h;}
  error=make_symmetries();if(error)return stats[0]=20+error;
  error=make_joint();if(error)return stats[0]=30+error;
  error=make_phase2_coupled();if(error)return stats[0]=40+error;
  return 0;
}
EXPORT("joint_bound") int joint_bound(int t,int f,int s){return nibble(joint_index(t,f,s));}

INLINE int phase1_bound(int t,int f,int s){
  int h=ts[t*S+s],q=fs[f*S+s];if(q>h)h=q;q=tf[t*F+f];if(q>h)h=q;
  if(h<JOINT_CAP){q=nibble(joint_index(t,f,s));if(q>h)h=q;}return h;
}
INLINE int phase2_bound(int c,int e,int s){
  int h=cs[c*24+s],q=es[e*24+s];if(q>h)h=q;
  q=ce[c*70+combination_of[e]];if(q>h)h=q;q=ec[e*70+combination_of[c]];if(q>h)h=q;
  q=p2_coupled_distance(c,e);if(q>h)h=q;return h;
}
/* Cold phase-one children cost two units; subgroup children and first solves cost one. */
INLINE int step(int second){
  if(second&&!first_mode&&leaf_limit&&leaf_left==0)return 0;
  if(!unlimited){U32 charge=second?1u:phase1_charge;if(total_left<charge||depth_left<charge){abort_depth=1;return 0;}total_left-=charge;depth_left-=charge;}
  if(second&&!first_mode&&leaf_limit)leaf_left--;return 1;
}
static int phase_two(int c,int e,int s,int remaining,int last,int at){
  if(c==0&&e==0&&s==0){length2=at;return 1;}
  if(remaining==0)return 0;
  int ci=c*18,ei=e*10,si=s*10;
  for(int k=0;k<10;k++){
    int m=phase_moves[k],face=phase_faces[k];if(face==last||face==last-3)continue;if(!step(1))return 0;
    int nc=cm[ci+m],ns=spm[si+k],h=cs[nc*24+ns];
    if(h>=remaining)goto reject_face;
    int ne=em[ei+k];h=es[ne*24+ns];if(h>=remaining)goto reject_face;
    h=ce[nc*70+combination_of[ne]];if(h>=remaining)goto reject_face;
    h=ec[ne*70+combination_of[nc]];if(h>=remaining)goto reject_face;
    h=p2_partial_distance(nc,p2_upper[ne]);if(h>=remaining)goto reject_face;
    h=p2_partial_distance(p2_down_corner[nc],p2_lower[ne]);if(h>=remaining)goto reject_face;
    path2[at]=m;if(phase_two(nc,ne,ns,remaining-1,face,at+1))return 1;
    if(abort_depth)return 0;
    continue;
    reject_face:
    /* Only consistent forward bounds can skip the other powers of a face. */
    if(h>remaining){if(k<3)k=2;else if(k>=5&&k<8)k=7;}
  }
  return 0;
}
static void append_move(U8 *out,int *length,U8 m){
  int n=*length,face=m/3;
  if(n&&out[n-1]/3==face){int power=((out[n-1]%3+1)+(m%3+1))&3;*length=n-1;if(power)append_move(out,length,face*3+power-1);return;}
  if(n>=2&&out[n-2]/3==face&&(out[n-1]/3==face+3||out[n-1]/3==face-3)){
    U8 opposite=out[n-1];*length=n-1;append_move(out,length,m);append_move(out,length,opposite);return;
  }
  out[n]=m;*length=n+1;
}
static int finish(int last){
  int upper=first_mode?max_phase2:(peel_mode?peel_limit:best_length+suffix_length)-depth1-1;if(upper>max_phase2)upper=max_phase2;
  if(upper<0)return 0;
  int c=leaf_corner_rank();
  if(cp_lower[c]>upper)return 0;
  const U8 *a=leaf_edge_permutation();
  int e=rank_perm(a,8,0),s=rank_perm(a+8,4,8),lower=phase2_bound(c,e,s);leaf_left=leaf_limit;
  for(int d=lower;d<=upper;d++){
    /* First solutions may merge a boundary face; the incumbent sweep keeps canonical branching. */
    if(!phase_two(c,e,s,d,first_mode?-1:last,0)){if(abort_depth||(!first_mode&&leaf_limit&&leaf_left==0))break;continue;}
    int count=0;for(int i=0;i<depth1;i++)append_move(candidate,&count,path1[i]);for(int i=0;i<length2;i++)append_move(candidate,&count,path2[i]);
    if(peel_mode)peel_limit=count;
    for(int i=0;i<suffix_length;i++)append_move(candidate,&count,peel_mode?peel_suffix[i]:options[7+i]);
    if(count<best_length||(peel_mode&&has_result&&count==best_length)){best_length=count;has_result=1;for(int i=0;i<count;i++)output[i]=candidate[i];}
    return first_mode||(has_result&&best_length<=14);
  }
  return 0;
}
/* Face groups preserve ascending move order and make whole-face rejection explicit. */
static int phase_one(int t,int f,int s,int remaining,int last,int at){
  if(remaining==0)return t==0&&f==0&&s==0&&finish(last);
  int ti=t*18,fi=f*18,si=s*18;
  for(int face=0;face<6;face++){
    if(face==last||face==last-3)continue;
    for(int power=0;power<3;power++){
      int m=face*3+power;
      if(remaining==1&&is_phase2[m])continue;
      if(!step(0))return 0;
      int nt=tm[ti+m],ns=sm[si+m];
      int h=ts[nt*S+ns];if(h>=remaining){if(h>remaining)break;continue;}
      int nf=fm[fi+m];
      h=fs[nf*S+ns];if(h>=remaining){if(h>remaining)break;continue;}
      h=tf[nt*F+nf];if(h>=remaining){if(h>remaining)break;continue;}
      if(remaining<=JOINT_CAP){h=nibble(joint_index(nt,nf,ns));if(h>=remaining){if(h>remaining)break;continue;}}
      path1[at]=m;invalidate_leaf_cache(at);
      if(phase_one(nt,nf,ns,remaining-1,face,at+1))return 1;
      if(abort_depth)return 0;
    }
  }
  return 0;
}
/* Mode two bounds a known prefix, but compares and retains normalized full words. */
EXPORT("probe") int probe(void){
  peel_mode=options[0]==2;
  first_mode=options[0]==1;probe_limit=options[1];unlimited=probe_limit==0;total_left=probe_limit;depth_left=0;
  phase1_charge=first_mode?1u:2u;
  best_length=options[2];int max_depth=options[3];max_phase2=options[4];leaf_limit=options[5];suffix_length=options[6];has_result=0;
  if(peel_mode)peel_limit=best_length-suffix_length;
  for(int i=0;i<40;i++)root[i]=input[i];
  for(int p=suffix_length-1;p>=0;p--){
    int m=peel_mode?peel_suffix[p]:options[7+p];
    for(int i=0;i<8;i++){int old=root[i];root[8+i]=(root[8+i]+moves[m][8+old])%3;root[i]=moves[m][old];}
    for(int i=0;i<12;i++){int old=root[16+i];root[28+i]^=moves[m][28+old];root[16+i]=moves[m][16+old];}
  }
  int t=encode_ori(root+8,7,3),f=encode_ori(root+28,11,2),s=slice_coordinate(root+16),minimum=options[10];
  int lower=minimum>12?minimum:phase1_bound(t,f,s);if(lower<minimum)lower=minimum;
  int depths=max_depth-lower+1;if(depths<=0)return -1;
  root_corner=rank_perm(root,8,0);
  reset_leaf_cache();
  U32 quota=probe_limit/depths,carry=probe_limit%depths;
  for(int d=lower;d<=max_depth;d++){
    if(!unlimited){if(total_left==0)break;if(first_mode)depth_left=total_left;else{carry+=quota;depth_left=carry<total_left?carry:total_left;}}
    depth1=d;abort_depth=0;stats[4]=d;
    if(phase_one(t,f,s,d,-1,0))break;
    if(!first_mode&&!unlimited)carry=depth_left;
    if(has_result&&best_length<=14)break;
  }
  stats[3]=unlimited?0:probe_limit-total_left;
  return has_result?best_length:-1;
}

