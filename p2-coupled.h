/* Original restricted-move corner / ordered-four-edge distances.
   Eight conjugation symmetries; exact through nine, lower bound ten thereafter. */
#define P2_EDGE 1680
#define P2_CLASSES 5240
#define P2_CAP 10
static U16 p2_class[P],p2_rep[P2_CLASSES],p2_class_move[P2_CLASSES*10];
static U8 p2_sym[P],p2_stable[P2_CLASSES],p2_distance[P2_CLASSES*P2_EDGE];
static U32 p2_base[P],p2_stats[4],p2_histogram[P2_CAP+1];
static U16 p2_edge_move[P2_EDGE*10],p2_edge_sym[P2_EDGE*8];
static U16 p2_upper[P],p2_lower[P],p2_down_corner[P];

INLINE int p2_rank_four(int a,int b,int c,int d){
  int value=a*7+b-(a<b);
  value=value*6+c-(a<c)-(b<c);
  return value*5+d-(a<d)-(b<d)-(c<d);
}
static void p2_unrank_four(int value,U8 *position){
  static const U16 weight[4]={210,30,5,1};U32 available=255;
  for(int i=0;i<4;i++){
    int digit=value/weight[i];value%=weight[i];U32 bits=available;
    while(digit--)bits&=bits-1;
    int slot=__builtin_ctz(bits);position[i]=slot;available^=1u<<slot;
  }
}
INLINE int p2_partial_distance(int c,int upper){
  return p2_distance[p2_base[c]+p2_edge_sym[upper*8+p2_sym[c]]];
}
INLINE int p2_coupled_distance(int c,int e){
  int h=p2_partial_distance(c,p2_upper[e]);
  int q=p2_partial_distance(p2_down_corner[c],p2_lower[e]);
  return h>q?h:q;
}

static int make_phase2_coupled(void){
  U8 a[8],b[8],position[8],transport[10][8];int classes=0;
  memset(p2_class,255,sizeof(p2_class));memset(p2_stats,0,sizeof(p2_stats));
  memset(p2_histogram,0,sizeof(p2_histogram));
  for(int raw=0;raw<P;raw++){
    unrank_perm(raw,8,a);
    for(int i=0;i<8;i++){position[a[i]]=i;b[i^4]=a[i]^4;}
    p2_upper[raw]=p2_rank_four(position[0],position[1],position[2],position[3]);
    p2_lower[raw]=p2_rank_four(position[4]^4,position[5]^4,position[6]^4,position[7]^4);
    p2_down_corner[raw]=rank_perm(b,8,0);
    if(p2_class[raw]!=65535)continue;
    if(classes==P2_CLASSES)return 1;
    int cls=classes++;U8 stable=0;p2_rep[cls]=raw;
    for(int symmetry=0;symmetry<8;symmetry++){
      for(int i=0;i<8;i++)b[corner_maps[symmetry][i]]=corner_maps[symmetry][a[i]];
      int image=rank_perm(b,8,0);
      if(image==raw)stable|=1u<<symmetry;
      if(p2_class[image]==65535){p2_class[image]=cls;p2_sym[image]=inverse_sym[symmetry];}
      else if(p2_class[image]!=cls)return 2;
    }
    p2_stable[cls]=stable;
  }
  if(classes!=P2_CLASSES)return 3;
  p2_stats[0]=classes;
  for(int raw=0;raw<P;raw++)p2_base[raw]=(U32)p2_class[raw]*P2_EDGE;
  for(int k=0;k<10;k++)for(int destination=0;destination<8;destination++){
    int source=moves[phase_moves[k]][16+destination];
    if(source>=8)return 4;
    transport[k][source]=destination;
  }
  for(int upper=0;upper<P2_EDGE;upper++){
    p2_unrank_four(upper,position);
    if(p2_rank_four(position[0],position[1],position[2],position[3])!=upper)return 5;
    for(int symmetry=0;symmetry<8;symmetry++){
      for(int i=0;i<4;i++)b[edge_maps[symmetry][i]]=edge_maps[symmetry][position[i]];
      p2_edge_sym[upper*8+symmetry]=p2_rank_four(b[0],b[1],b[2],b[3]);
    }
    for(int k=0;k<10;k++)p2_edge_move[upper*10+k]=p2_rank_four(
      transport[k][position[0]],transport[k][position[1]],transport[k][position[2]],transport[k][position[3]]);
  }
  for(int cls=0;cls<classes;cls++)for(int k=0;k<10;k++){
    int next=cm[p2_rep[cls]*18+phase_moves[k]];
    p2_class_move[cls*10+k]=p2_class[next]*8+p2_sym[next];
  }
  memset(p2_distance,P2_CAP,sizeof(p2_distance));
  U32 head=0,tail=1,occupancy=1,marked=1;queue[0]=0;p2_distance[0]=0;
  p2_histogram[0]=1;p2_stats[2]=1;
  while(occupancy){
    U32 value=queue[head++];if(head==QUEUE_CAP)head=0;occupancy--;
    int cls=value/P2_EDGE,upper=value%P2_EDGE,depth=p2_distance[value]+1;
    if(depth>=P2_CAP)return 6;
    for(int k=0;k<10;k++){
      int packed=p2_class_move[cls*10+k],next_class=packed>>3;
      int next_upper=p2_edge_sym[p2_edge_move[upper*10+k]*8+(packed&7)];
      U32 base=(U32)next_class*P2_EDGE,next=base+next_upper;
      if(p2_distance[next]!=P2_CAP)continue;
      U8 stable=p2_stable[next_class];
      for(int symmetry=0;symmetry<8;symmetry++)if(stable&(1u<<symmetry)){
        U32 image=base+p2_edge_sym[next_upper*8+symmetry];
        if(p2_distance[image]!=P2_CAP){if(p2_distance[image]!=depth)return 7;continue;}
        if(depth<P2_CAP-1&&occupancy==QUEUE_CAP)return 8;
        p2_distance[image]=depth;p2_histogram[depth]++;marked++;
        if(depth<P2_CAP-1){
          queue[tail++]=image;if(tail==QUEUE_CAP)tail=0;occupancy++;
          if(occupancy>p2_stats[2])p2_stats[2]=occupancy;
        }
      }
    }
  }
  p2_stats[1]=marked;p2_stats[3]=P2_CAP;
  p2_histogram[P2_CAP]=(U32)classes*P2_EDGE-marked;
  return 0;
}
EXPORT("phase2_corner_edge_bound") int phase2_corner_edge_bound(int c,int upper){return p2_partial_distance(c,upper);}
EXPORT("phase2_coupled_bound") int phase2_coupled_bound(int c,int e){return p2_coupled_distance(c,e);}
