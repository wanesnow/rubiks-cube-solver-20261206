/* Own all-eight-corner bound, exact through nine and admissibly capped at ten.
   This is for total-length pruning in deeper probes, not the fast incumbent pass. */
#define CORNER_CLASSES 2768
static U16 cp_class[P],cp_rep[CORNER_CLASSES],cp_stable[CORNER_CLASSES],cp_class_move[CORNER_CLASSES*18];
static U8 cp_canon[P],corner_pattern[CORNER_CLASSES*T];
static U32 corner_stats[3],corner_histogram[10];
INLINE int corner_distance(int c,int t){
  return corner_pattern[(U32)cp_class[c]*T+twist_sym[t*16+cp_canon[c]]];
}
static int make_total_corners(void){
  U8 a[8],b[8];int classes=0;
  memset(cp_class,255,sizeof(cp_class));memset(corner_histogram,0,sizeof(corner_histogram));
  for(int c=0;c<P;c++){
    if(cp_class[c]!=65535)continue;
    if(classes==CORNER_CLASSES)return 1;
    int cls=classes++;cp_rep[cls]=c;unrank_perm(c,8,a);U16 fixed=0;
    for(int symmetry=0;symmetry<16;symmetry++){
      for(int i=0;i<8;i++)b[corner_maps[symmetry][i]]=corner_maps[symmetry][a[i]];
      int image=rank_perm(b,8,0);
      if(image==c)fixed|=1u<<symmetry;
      if(cp_class[image]==65535){cp_class[image]=cls;cp_canon[image]=inverse_sym[symmetry];}
    }
    cp_stable[cls]=fixed;
  }
  if(classes!=CORNER_CLASSES)return 1;
  for(int cls=0;cls<classes;cls++)for(int m=0;m<18;m++){
    int next=cm[cp_rep[cls]*18+m];cp_class_move[cls*18+m]=cp_class[next]*16+cp_canon[next];
  }
  memset(corner_pattern,10,sizeof(corner_pattern));U32 head=0,tail=1,marked=1;
  queue[0]=0;corner_pattern[0]=0;corner_histogram[0]=1;
  while(head<tail){
    U32 value=queue[head++];int cls=value/T,t=value%T,depth=corner_pattern[value]+1;
    for(int m=0;m<18;m++){
      int packed=cp_class_move[cls*18+m],next_class=packed>>4;
      int next_twist=twist_sym[tm[t*18+m]*16+(packed&15)];
      U32 base=(U32)next_class*T,next=base+next_twist;
      if(corner_pattern[next]!=10)continue;
      U16 stable=cp_stable[next_class];
      for(int symmetry=0;symmetry<16;symmetry++)if(stable&(1u<<symmetry)){
        U32 image=base+twist_sym[next_twist*16+symmetry];
        if(corner_pattern[image]!=10)continue;
        corner_pattern[image]=depth;corner_histogram[depth]++;marked++;
        if(depth<9){if(tail==QUEUE_CAP)return 2;queue[tail++]=image;}
      }
    }
  }
  corner_stats[0]=classes;corner_stats[1]=tail;corner_stats[2]=marked;return 0;
}
EXPORT("total_corner_bound") int total_corner_bound(int c,int t){return corner_distance(c,t);}
