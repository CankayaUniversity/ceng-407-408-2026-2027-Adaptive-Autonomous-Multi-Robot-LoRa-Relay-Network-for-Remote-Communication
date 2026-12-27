/* Algebraic connectivity of the three-vehicle graph (NFR-10). */
#ifndef LRN_GRAPH_H
#define LRN_GRAPH_H
/* Second-smallest Laplacian eigenvalue for link weights a, b, c >= 0 between
 * the three node pairs. Greater than zero if and only if the chain is connected. */
float lrn_lambda2(float a, float b, float c);
#endif
