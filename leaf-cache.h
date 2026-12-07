/* Original lazy phase-one prefix cache. A branch invalidates only its changed
   suffix; a subgroup leaf rebuilds corners/edges from the longest valid prefix.
   Per-probe reset follows left-premoves and ranking of the actual root. */
static U16 cached_corners[33];
static U8 cached_edges[33][12];
static int cached_corner_depth,cached_edge_depth;
INLINE void reset_leaf_cache(void){
  cached_corner_depth=cached_edge_depth=0;cached_corners[0]=root_corner;
  for(int i=0;i<12;i++)cached_edges[0][i]=root[16+i];
}
INLINE void invalidate_leaf_cache(int depth){
  if(cached_corner_depth>depth)cached_corner_depth=depth;
  if(cached_edge_depth>depth)cached_edge_depth=depth;
}
INLINE int prefix_corner_rank(int depth){
  for(int i=cached_corner_depth;i<depth;i++)cached_corners[i+1]=cm[cached_corners[i]*18+path1[i]];
  cached_corner_depth=depth;return cached_corners[depth];
}
INLINE int leaf_corner_rank(void){return prefix_corner_rank(depth1);}
INLINE const U8 *leaf_edge_permutation(void){
  for(int i=cached_edge_depth;i<depth1;i++){
    int m=path1[i];for(int j=0;j<12;j++)cached_edges[i+1][j]=cached_edges[i][moves[m][16+j]];
  }
  cached_edge_depth=depth1;return cached_edges[depth1];
}
