/**
 * @file marching_cubes.cpp
 * @brief Marching Cubes implementation with edge tables and vertex deduplication.
 */
#include "geometry/marching_cubes.h"
#include "simulation/sdf.h"
#include <unordered_map>
#include <cmath>
#include <iostream>

namespace sloshing {

// Edge table: for each of 256 cube configurations, a 12-bit mask of intersected edges.
static const uint16_t edge_table[256] = {
    0x000, 0x109, 0x203, 0x30a, 0x406, 0x50f, 0x605, 0x70c,
    0x80c, 0x905, 0xa0f, 0xb06, 0xc0a, 0xd03, 0xe09, 0xf00,
    0x190, 0x099, 0x393, 0x29a, 0x596, 0x49f, 0x795, 0x69c,
    0x99c, 0x895, 0xb9f, 0xa96, 0xd9a, 0xc93, 0xf99, 0xe90,
    0x230, 0x339, 0x033, 0x13a, 0x636, 0x73f, 0x435, 0x53c,
    0xa3c, 0xb35, 0x83f, 0x936, 0xe3a, 0xf33, 0xc39, 0xd30,
    0x3a0, 0x2a9, 0x1a3, 0x0aa, 0x7a6, 0x6af, 0x5a5, 0x4ac,
    0xbac, 0xaa5, 0x9af, 0x8a6, 0xfaa, 0xea3, 0xda9, 0xca0,
    0x460, 0x569, 0x663, 0x76a, 0x066, 0x16f, 0x265, 0x36c,
    0xc6c, 0xd65, 0xe6f, 0xf66, 0x86a, 0x963, 0xa69, 0xb60,
    0x5f0, 0x4f9, 0x7f3, 0x6fa, 0x1f6, 0x0ff, 0x3f5, 0x2fc,
    0xdfc, 0xcf5, 0xfff, 0xef6, 0x9fa, 0x8f3, 0xbf9, 0xaf0,
    0x650, 0x759, 0x453, 0x55a, 0x256, 0x35f, 0x055, 0x15c,
    0xe5c, 0xf55, 0xc5f, 0xd56, 0xa5a, 0xb53, 0x859, 0x950,
    0x7c0, 0x6c9, 0x5c3, 0x4ca, 0x3c6, 0x2cf, 0x1c5, 0x0cc,
    0xfcc, 0xec5, 0xdcf, 0xcc6, 0xbca, 0xac3, 0x9c9, 0x8c0,
    0x8c0, 0x9c9, 0xac3, 0xbca, 0xcc6, 0xdcf, 0xec5, 0xfcc,
    0x0cc, 0x1c5, 0x2cf, 0x3c6, 0x4ca, 0x5c3, 0x6c9, 0x7c0,
    0x950, 0x859, 0xb53, 0xa5a, 0xd56, 0xc5f, 0xf55, 0xe5c,
    0x15c, 0x055, 0x35f, 0x256, 0x55a, 0x453, 0x759, 0x650,
    0xaf0, 0xbf9, 0x8f3, 0x9fa, 0xef6, 0xfff, 0xcf5, 0xdfc,
    0x2fc, 0x3f5, 0x0ff, 0x1f6, 0x6fa, 0x7f3, 0x4f9, 0x5f0,
    0xb60, 0xa69, 0x963, 0x86a, 0xf66, 0xe6f, 0xd65, 0xc6c,
    0x36c, 0x265, 0x16f, 0x066, 0x76a, 0x663, 0x569, 0x460,
    0xca0, 0xda9, 0xea3, 0xfaa, 0x8a6, 0x9af, 0xaa5, 0xbac,
    0x4ac, 0x5a5, 0x6af, 0x7a6, 0x0aa, 0x1a3, 0x2a9, 0x3a0,
    0xd30, 0xc39, 0xf33, 0xe3a, 0x936, 0x83f, 0xb35, 0xa3c,
    0x53c, 0x435, 0x73f, 0x636, 0x13a, 0x033, 0x339, 0x230,
    0xe90, 0xf99, 0xc93, 0xd9a, 0xa96, 0xb9f, 0x895, 0x99c,
    0x69c, 0x795, 0x49f, 0x596, 0x29a, 0x393, 0x099, 0x190,
    0xf00, 0xe09, 0xd03, 0xc0a, 0xb06, 0xa0f, 0x905, 0x80c,
    0x70c, 0x605, 0x50f, 0x406, 0x30a, 0x203, 0x109, 0x000
};

// Triangle table: for each of 256 cube configurations, up to 5 triangles
// (15 edge indices), terminated by -1.
static const int tri_table[256][16] = {
    {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  8,  3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  1,  9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  8,  3,  9,  8,  1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  2, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  8,  3,  1,  2, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 9,  2, 10,  0,  2,  9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 2,  8,  3,  2, 10,  8, 10,  9,  8, -1, -1, -1, -1, -1, -1, -1},
    { 3, 11,  2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0, 11,  2,  8, 11,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  9,  0,  2,  3, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 1, 11,  2,  1,  9, 11,  9,  8, 11, -1, -1, -1, -1, -1, -1, -1},
    { 3, 10,  1, 11, 10,  3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0, 10,  1,  0,  8, 10,  8, 11, 10, -1, -1, -1, -1, -1, -1, -1},
    { 3,  9,  0,  3, 11,  9, 11, 10,  9, -1, -1, -1, -1, -1, -1, -1},
    { 9,  8, 10, 10,  8, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 4,  7,  8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 4,  3,  0,  7,  3,  4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  1,  9,  8,  4,  7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 4,  1,  9,  4,  7,  1,  7,  3,  1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  2, 10,  8,  4,  7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 3,  4,  7,  3,  0,  4,  1,  2, 10, -1, -1, -1, -1, -1, -1, -1},
    { 9,  2, 10,  9,  0,  2,  8,  4,  7, -1, -1, -1, -1, -1, -1, -1},
    { 2, 10,  9,  2,  9,  7,  2,  7,  3,  7,  9,  4, -1, -1, -1, -1},
    { 8,  4,  7,  3, 11,  2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {11,  4,  7, 11,  2,  4,  2,  0,  4, -1, -1, -1, -1, -1, -1, -1},
    { 9,  0,  1,  8,  4,  7,  2,  3, 11, -1, -1, -1, -1, -1, -1, -1},
    { 4,  7, 11,  9,  4, 11,  9, 11,  2,  9,  2,  1, -1, -1, -1, -1},
    { 3, 10,  1,  3, 11, 10,  7,  8,  4, -1, -1, -1, -1, -1, -1, -1},
    { 1, 11, 10,  1,  4, 11,  1,  0,  4,  7, 11,  4, -1, -1, -1, -1},
    { 4,  7,  8,  9,  0, 11,  9, 11, 10, 11,  0,  3, -1, -1, -1, -1},
    { 4,  7, 11,  4, 11,  9,  9, 11, 10, -1, -1, -1, -1, -1, -1, -1},
    { 9,  5,  4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 9,  5,  4,  0,  8,  3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  5,  4,  1,  5,  0, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 8,  5,  4,  8,  3,  5,  3,  1,  5, -1, -1, -1, -1, -1, -1, -1},
    { 1,  2, 10,  9,  5,  4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 3,  0,  8,  1,  2, 10,  4,  9,  5, -1, -1, -1, -1, -1, -1, -1},
    { 5,  2, 10,  5,  4,  2,  4,  0,  2, -1, -1, -1, -1, -1, -1, -1},
    { 2, 10,  5,  3,  2,  5,  3,  5,  4,  3,  4,  8, -1, -1, -1, -1},
    { 9,  5,  4,  2,  3, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0, 11,  2,  0,  8, 11,  4,  9,  5, -1, -1, -1, -1, -1, -1, -1},
    { 0,  5,  4,  0,  1,  5,  2,  3, 11, -1, -1, -1, -1, -1, -1, -1},
    { 2,  1,  5,  2,  5,  8,  2,  8, 11,  4,  8,  5, -1, -1, -1, -1},
    {10,  3, 11, 10,  1,  3,  9,  5,  4, -1, -1, -1, -1, -1, -1, -1},
    { 4,  9,  5,  0,  8,  1,  8, 10,  1,  8, 11, 10, -1, -1, -1, -1},
    { 5,  4,  0,  5,  0, 11,  5, 11, 10, 11,  0,  3, -1, -1, -1, -1},
    { 5,  4,  8,  5,  8, 10, 10,  8, 11, -1, -1, -1, -1, -1, -1, -1},
    { 9,  7,  8,  5,  7,  9, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 9,  3,  0,  9,  5,  3,  5,  7,  3, -1, -1, -1, -1, -1, -1, -1},
    { 0,  7,  8,  0,  1,  7,  1,  5,  7, -1, -1, -1, -1, -1, -1, -1},
    { 1,  5,  3,  3,  5,  7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 9,  7,  8,  9,  5,  7, 10,  1,  2, -1, -1, -1, -1, -1, -1, -1},
    {10,  1,  2,  9,  5,  0,  5,  3,  0,  5,  7,  3, -1, -1, -1, -1},
    { 8,  0,  2,  8,  2,  5,  8,  5,  7, 10,  5,  2, -1, -1, -1, -1},
    { 2, 10,  5,  2,  5,  3,  3,  5,  7, -1, -1, -1, -1, -1, -1, -1},
    { 7,  9,  5,  7,  8,  9,  3, 11,  2, -1, -1, -1, -1, -1, -1, -1},
    { 9,  5,  7,  9,  7,  2,  9,  2,  0,  2,  7, 11, -1, -1, -1, -1},
    { 2,  3, 11,  0,  1,  8,  1,  7,  8,  1,  5,  7, -1, -1, -1, -1},
    {11,  2,  1, 11,  1,  7,  7,  1,  5, -1, -1, -1, -1, -1, -1, -1},
    { 9,  5,  8,  8,  5,  7, 10,  1,  3, 10,  3, 11, -1, -1, -1, -1},
    { 5,  7,  0,  5,  0,  9,  7, 11,  0,  1,  0, 10, 11, 10,  0, -1},
    {11, 10,  0, 11,  0,  3, 10,  5,  0,  8,  0,  7,  5,  7,  0, -1},
    {11, 10,  5,  7, 11,  5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {10,  6,  5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  8,  3,  5, 10,  6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 9,  0,  1,  5, 10,  6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  8,  3,  1,  9,  8,  5, 10,  6, -1, -1, -1, -1, -1, -1, -1},
    { 1,  6,  5,  2,  6,  1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  6,  5,  1,  2,  6,  3,  0,  8, -1, -1, -1, -1, -1, -1, -1},
    { 9,  6,  5,  9,  0,  6,  0,  2,  6, -1, -1, -1, -1, -1, -1, -1},
    { 5,  9,  8,  5,  8,  2,  5,  2,  6,  3,  2,  8, -1, -1, -1, -1},
    { 2,  3, 11, 10,  6,  5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {11,  0,  8, 11,  2,  0, 10,  6,  5, -1, -1, -1, -1, -1, -1, -1},
    { 0,  1,  9,  2,  3, 11,  5, 10,  6, -1, -1, -1, -1, -1, -1, -1},
    { 5, 10,  6,  1,  9,  2,  9, 11,  2,  9,  8, 11, -1, -1, -1, -1},
    { 6,  3, 11,  6,  5,  3,  5,  1,  3, -1, -1, -1, -1, -1, -1, -1},
    { 0,  8, 11,  0, 11,  5,  0,  5,  1,  5, 11,  6, -1, -1, -1, -1},
    { 3, 11,  6,  0,  3,  6,  0,  6,  5,  0,  5,  9, -1, -1, -1, -1},
    { 6,  5,  9,  6,  9, 11, 11,  9,  8, -1, -1, -1, -1, -1, -1, -1},
    { 5, 10,  6,  4,  7,  8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 4,  3,  0,  4,  7,  3,  6,  5, 10, -1, -1, -1, -1, -1, -1, -1},
    { 1,  9,  0,  5, 10,  6,  8,  4,  7, -1, -1, -1, -1, -1, -1, -1},
    {10,  6,  5,  1,  9,  7,  1,  7,  3,  7,  9,  4, -1, -1, -1, -1},
    { 6,  1,  2,  6,  5,  1,  4,  7,  8, -1, -1, -1, -1, -1, -1, -1},
    { 1,  2,  5,  5,  2,  6,  3,  0,  4,  3,  4,  7, -1, -1, -1, -1},
    { 8,  4,  7,  9,  0,  5,  0,  6,  5,  0,  2,  6, -1, -1, -1, -1},
    { 7,  3,  9,  7,  9,  4,  3,  2,  9,  5,  9,  6,  2,  6,  9, -1},
    { 3, 11,  2,  7,  8,  4, 10,  6,  5, -1, -1, -1, -1, -1, -1, -1},
    { 5, 10,  6,  4,  7,  2,  4,  2,  0,  2,  7, 11, -1, -1, -1, -1},
    { 0,  1,  9,  4,  7,  8,  2,  3, 11,  5, 10,  6, -1, -1, -1, -1},
    { 9,  2,  1,  9, 11,  2,  9,  4, 11,  7, 11,  4,  5, 10,  6, -1},
    { 8,  4,  7,  3, 11,  5,  3,  5,  1,  5, 11,  6, -1, -1, -1, -1},
    { 5,  1, 11,  5, 11,  6,  1,  0, 11,  7, 11,  4,  0,  4, 11, -1},
    { 0,  5,  9,  0,  6,  5,  0,  3,  6, 11,  6,  3,  8,  4,  7, -1},
    { 6,  5,  9,  6,  9, 11,  4,  7,  9,  7, 11,  9, -1, -1, -1, -1},
    {10,  4,  9,  6,  4, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 4, 10,  6,  4,  9, 10,  0,  8,  3, -1, -1, -1, -1, -1, -1, -1},
    {10,  0,  1, 10,  6,  0,  6,  4,  0, -1, -1, -1, -1, -1, -1, -1},
    { 8,  3,  1,  8,  1,  6,  8,  6,  4,  6,  1, 10, -1, -1, -1, -1},
    { 1,  4,  9,  1,  2,  4,  2,  6,  4, -1, -1, -1, -1, -1, -1, -1},
    { 3,  0,  8,  1,  2,  9,  2,  4,  9,  2,  6,  4, -1, -1, -1, -1},
    { 0,  2,  4,  4,  2,  6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 8,  3,  2,  8,  2,  4,  4,  2,  6, -1, -1, -1, -1, -1, -1, -1},
    {10,  4,  9, 10,  6,  4, 11,  2,  3, -1, -1, -1, -1, -1, -1, -1},
    { 0,  8,  2,  2,  8, 11,  4,  9, 10,  4, 10,  6, -1, -1, -1, -1},
    { 3, 11,  2,  0,  1,  6,  0,  6,  4,  6,  1, 10, -1, -1, -1, -1},
    { 6,  4,  1,  6,  1, 10,  4,  8,  1,  2,  1, 11,  8, 11,  1, -1},
    { 9,  6,  4,  9,  3,  6,  9,  1,  3, 11,  6,  3, -1, -1, -1, -1},
    { 8, 11,  1,  8,  1,  0, 11,  6,  1,  9,  1,  4,  6,  4,  1, -1},
    { 3, 11,  6,  3,  6,  0,  0,  6,  4, -1, -1, -1, -1, -1, -1, -1},
    { 6,  4,  8, 11,  6,  8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 7, 10,  6,  7,  8, 10,  8,  9, 10, -1, -1, -1, -1, -1, -1, -1},
    { 0,  7,  3,  0, 10,  7,  0,  9, 10,  6,  7, 10, -1, -1, -1, -1},
    {10,  6,  7,  1, 10,  7,  1,  7,  8,  1,  8,  0, -1, -1, -1, -1},
    {10,  6,  7, 10,  7,  1,  1,  7,  3, -1, -1, -1, -1, -1, -1, -1},
    { 1,  2,  6,  1,  6,  8,  1,  8,  9,  8,  6,  7, -1, -1, -1, -1},
    { 2,  6,  9,  2,  9,  1,  6,  7,  9,  0,  9,  3,  7,  3,  9, -1},
    { 7,  8,  0,  7,  0,  6,  6,  0,  2, -1, -1, -1, -1, -1, -1, -1},
    { 7,  3,  2,  6,  7,  2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 2,  3, 11, 10,  6,  8, 10,  8,  9,  8,  6,  7, -1, -1, -1, -1},
    { 2,  0,  7,  2,  7, 11,  0,  9,  7,  6,  7, 10,  9, 10,  7, -1},
    { 1,  8,  0,  1,  7,  8,  1, 10,  7,  6,  7, 10,  2,  3, 11, -1},
    {11,  2,  1, 11,  1,  7, 10,  6,  1,  6,  7,  1, -1, -1, -1, -1},
    { 8,  9,  6,  8,  6,  7,  9,  1,  6, 11,  6,  3,  1,  3,  6, -1},
    { 0,  9,  1, 11,  6,  7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 7,  8,  0,  7,  0,  6,  3, 11,  0, 11,  6,  0, -1, -1, -1, -1},
    { 7, 11,  6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 7,  6, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 3,  0,  8, 11,  7,  6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  1,  9, 11,  7,  6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 8,  1,  9,  8,  3,  1, 11,  7,  6, -1, -1, -1, -1, -1, -1, -1},
    {10,  1,  2,  6, 11,  7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  2, 10,  3,  0,  8,  6, 11,  7, -1, -1, -1, -1, -1, -1, -1},
    { 2,  9,  0,  2, 10,  9,  6, 11,  7, -1, -1, -1, -1, -1, -1, -1},
    { 6, 11,  7,  2, 10,  3, 10,  8,  3, 10,  9,  8, -1, -1, -1, -1},
    { 7,  2,  3,  6,  2,  7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 7,  0,  8,  7,  6,  0,  6,  2,  0, -1, -1, -1, -1, -1, -1, -1},
    { 2,  7,  6,  2,  3,  7,  0,  1,  9, -1, -1, -1, -1, -1, -1, -1},
    { 1,  6,  2,  1,  8,  6,  1,  9,  8,  8,  7,  6, -1, -1, -1, -1},
    {10,  7,  6, 10,  1,  7,  1,  3,  7, -1, -1, -1, -1, -1, -1, -1},
    {10,  7,  6,  1,  7, 10,  1,  8,  7,  1,  0,  8, -1, -1, -1, -1},
    { 0,  3,  7,  0,  7, 10,  0, 10,  9,  6, 10,  7, -1, -1, -1, -1},
    { 7,  6, 10,  7, 10,  8,  8, 10,  9, -1, -1, -1, -1, -1, -1, -1},
    { 6,  8,  4, 11,  8,  6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 3,  6, 11,  3,  0,  6,  0,  4,  6, -1, -1, -1, -1, -1, -1, -1},
    { 8,  6, 11,  8,  4,  6,  9,  0,  1, -1, -1, -1, -1, -1, -1, -1},
    { 9,  4,  6,  9,  6,  3,  9,  3,  1, 11,  3,  6, -1, -1, -1, -1},
    { 6,  8,  4,  6, 11,  8,  2, 10,  1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  2, 10,  3,  0, 11,  0,  6, 11,  0,  4,  6, -1, -1, -1, -1},
    { 4, 11,  8,  4,  6, 11,  0,  2,  9,  2, 10,  9, -1, -1, -1, -1},
    {10,  9,  3, 10,  3,  2,  9,  4,  3, 11,  3,  6,  4,  6,  3, -1},
    { 8,  2,  3,  8,  4,  2,  4,  6,  2, -1, -1, -1, -1, -1, -1, -1},
    { 0,  4,  2,  4,  6,  2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  9,  0,  2,  3,  4,  2,  4,  6,  4,  3,  8, -1, -1, -1, -1},
    { 1,  9,  4,  1,  4,  2,  2,  4,  6, -1, -1, -1, -1, -1, -1, -1},
    { 8,  1,  3,  8,  6,  1,  8,  4,  6,  6, 10,  1, -1, -1, -1, -1},
    {10,  1,  0, 10,  0,  6,  6,  0,  4, -1, -1, -1, -1, -1, -1, -1},
    { 4,  6,  3,  4,  3,  8,  6, 10,  3,  0,  3,  9, 10,  9,  3, -1},
    {10,  9,  4,  6, 10,  4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 4,  9,  5,  7,  6, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  8,  3,  4,  9,  5, 11,  7,  6, -1, -1, -1, -1, -1, -1, -1},
    { 5,  0,  1,  5,  4,  0,  7,  6, 11, -1, -1, -1, -1, -1, -1, -1},
    {11,  7,  6,  8,  3,  4,  3,  5,  4,  3,  1,  5, -1, -1, -1, -1},
    { 9,  5,  4, 10,  1,  2,  7,  6, 11, -1, -1, -1, -1, -1, -1, -1},
    { 6, 11,  7,  1,  2, 10,  0,  8,  3,  4,  9,  5, -1, -1, -1, -1},
    { 7,  6, 11,  5,  4, 10,  4,  2, 10,  4,  0,  2, -1, -1, -1, -1},
    { 3,  4,  8,  3,  5,  4,  3,  2,  5, 10,  5,  2, 11,  7,  6, -1},
    { 7,  2,  3,  7,  6,  2,  5,  4,  9, -1, -1, -1, -1, -1, -1, -1},
    { 9,  5,  4,  0,  8,  6,  0,  6,  2,  6,  8,  7, -1, -1, -1, -1},
    { 3,  6,  2,  3,  7,  6,  1,  5,  0,  5,  4,  0, -1, -1, -1, -1},
    { 6,  2,  8,  6,  8,  7,  2,  1,  8,  4,  8,  5,  1,  5,  8, -1},
    { 9,  5,  4, 10,  1,  6,  1,  7,  6,  1,  3,  7, -1, -1, -1, -1},
    { 1,  6, 10,  1,  7,  6,  1,  0,  7,  8,  7,  0,  9,  5,  4, -1},
    { 4,  0, 10,  4, 10,  5,  0,  3, 10,  6, 10,  7,  3,  7, 10, -1},
    { 7,  6, 10,  7, 10,  8,  5,  4, 10,  4,  8, 10, -1, -1, -1, -1},
    { 6,  9,  5,  6, 11,  9, 11,  8,  9, -1, -1, -1, -1, -1, -1, -1},
    { 3,  6, 11,  0,  6,  3,  0,  5,  6,  0,  9,  5, -1, -1, -1, -1},
    { 0, 11,  8,  0,  5, 11,  0,  1,  5,  5,  6, 11, -1, -1, -1, -1},
    { 6, 11,  3,  6,  3,  5,  5,  3,  1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  2, 10,  9,  5, 11,  9, 11,  8, 11,  5,  6, -1, -1, -1, -1},
    { 0, 11,  3,  0,  6, 11,  0,  9,  6,  5,  6,  9,  1,  2, 10, -1},
    {11,  8,  5, 11,  5,  6,  8,  0,  5, 10,  5,  2,  0,  2,  5, -1},
    { 6, 11,  3,  6,  3,  5,  2, 10,  3, 10,  5,  3, -1, -1, -1, -1},
    { 5,  8,  9,  5,  2,  8,  5,  6,  2,  3,  8,  2, -1, -1, -1, -1},
    { 9,  5,  6,  9,  6,  0,  0,  6,  2, -1, -1, -1, -1, -1, -1, -1},
    { 1,  5,  8,  1,  8,  0,  5,  6,  8,  3,  8,  2,  6,  2,  8, -1},
    { 1,  5,  6,  2,  1,  6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  3,  6,  1,  6, 10,  3,  8,  6,  5,  6,  9,  8,  9,  6, -1},
    {10,  1,  0, 10,  0,  6,  9,  5,  0,  5,  6,  0, -1, -1, -1, -1},
    { 0,  3,  8,  5,  6, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {10,  5,  6, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {11,  5, 10,  7,  5, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {11,  5, 10, 11,  7,  5,  8,  3,  0, -1, -1, -1, -1, -1, -1, -1},
    { 5, 11,  7,  5, 10, 11,  1,  9,  0, -1, -1, -1, -1, -1, -1, -1},
    {10,  7,  5, 10, 11,  7,  9,  8,  1,  8,  3,  1, -1, -1, -1, -1},
    {11,  1,  2, 11,  7,  1,  7,  5,  1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  8,  3,  1,  2,  7,  1,  7,  5,  7,  2, 11, -1, -1, -1, -1},
    { 9,  7,  5,  9,  2,  7,  9,  0,  2,  2, 11,  7, -1, -1, -1, -1},
    { 7,  5,  2,  7,  2, 11,  5,  9,  2,  3,  2,  8,  9,  8,  2, -1},
    { 2,  5, 10,  2,  3,  5,  3,  7,  5, -1, -1, -1, -1, -1, -1, -1},
    { 8,  2,  0,  8,  5,  2,  8,  7,  5, 10,  2,  5, -1, -1, -1, -1},
    { 9,  0,  1,  5, 10,  3,  5,  3,  7,  3, 10,  2, -1, -1, -1, -1},
    { 9,  8,  2,  9,  2,  1,  8,  7,  2, 10,  2,  5,  7,  5,  2, -1},
    { 1,  3,  5,  3,  7,  5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  8,  7,  0,  7,  1,  1,  7,  5, -1, -1, -1, -1, -1, -1, -1},
    { 9,  0,  3,  9,  3,  5,  5,  3,  7, -1, -1, -1, -1, -1, -1, -1},
    { 9,  8,  7,  5,  9,  7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 5,  8,  4,  5, 10,  8, 10, 11,  8, -1, -1, -1, -1, -1, -1, -1},
    { 5,  0,  4,  5, 11,  0,  5, 10, 11, 11,  3,  0, -1, -1, -1, -1},
    { 0,  1,  9,  8,  4, 10,  8, 10, 11, 10,  4,  5, -1, -1, -1, -1},
    {10, 11,  4, 10,  4,  5, 11,  3,  4,  9,  4,  1,  3,  1,  4, -1},
    { 2,  5,  1,  2,  8,  5,  2, 11,  8,  4,  5,  8, -1, -1, -1, -1},
    { 0,  4, 11,  0, 11,  3,  4,  5, 11,  2, 11,  1,  5,  1, 11, -1},
    { 0,  2,  5,  0,  5,  9,  2, 11,  5,  4,  5,  8, 11,  8,  5, -1},
    { 9,  4,  5,  2, 11,  3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 2,  5, 10,  3,  5,  2,  3,  4,  5,  3,  8,  4, -1, -1, -1, -1},
    { 5, 10,  2,  5,  2,  4,  4,  2,  0, -1, -1, -1, -1, -1, -1, -1},
    { 3, 10,  2,  3,  5, 10,  3,  8,  5,  4,  5,  8,  0,  1,  9, -1},
    { 5, 10,  2,  5,  2,  4,  1,  9,  2,  9,  4,  2, -1, -1, -1, -1},
    { 8,  4,  5,  8,  5,  3,  3,  5,  1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  4,  5,  1,  0,  5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 8,  4,  5,  8,  5,  3,  9,  0,  5,  0,  3,  5, -1, -1, -1, -1},
    { 9,  4,  5, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 4, 11,  7,  4,  9, 11,  9, 10, 11, -1, -1, -1, -1, -1, -1, -1},
    { 0,  8,  3,  4,  9,  7,  9, 11,  7,  9, 10, 11, -1, -1, -1, -1},
    { 1, 10, 11,  1, 11,  4,  1,  4,  0,  7,  4, 11, -1, -1, -1, -1},
    { 3,  1,  4,  3,  4,  8,  1, 10,  4,  7,  4, 11, 10, 11,  4, -1},
    { 4, 11,  7,  9, 11,  4,  9,  2, 11,  9,  1,  2, -1, -1, -1, -1},
    { 9,  7,  4,  9, 11,  7,  9,  1, 11,  2, 11,  1,  0,  8,  3, -1},
    {11,  7,  4,  11,  4,  2,  2,  4,  0, -1, -1, -1, -1, -1, -1, -1},
    {11,  7,  4, 11,  4,  2,  8,  3,  4,  3,  2,  4, -1, -1, -1, -1},
    { 2,  9, 10,  2,  7,  9,  2,  3,  7,  7,  4,  9, -1, -1, -1, -1},
    { 9, 10,  7,  9,  7,  4, 10,  2,  7,  8,  7,  0,  2,  0,  7, -1},
    { 3,  7, 10,  3, 10,  2,  7,  4, 10,  1, 10,  0,  4,  0, 10, -1},
    { 1, 10,  2,  8,  7,  4, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 4,  9,  1,  4,  1,  7,  7,  1,  3, -1, -1, -1, -1, -1, -1, -1},
    { 4,  9,  1,  4,  1,  7,  0,  8,  1,  8,  7,  1, -1, -1, -1, -1},
    { 4,  0,  3,  7,  4,  3, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 4,  8,  7, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 9, 10,  8, 10, 11,  8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 3,  0,  9,  3,  9, 11, 11,  9, 10, -1, -1, -1, -1, -1, -1, -1},
    { 0,  1, 10,  0, 10,  8,  8, 10, 11, -1, -1, -1, -1, -1, -1, -1},
    { 3,  1, 10, 11,  3, 10, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  2, 11,  1, 11,  9,  9, 11,  8, -1, -1, -1, -1, -1, -1, -1},
    { 3,  0,  9,  3,  9, 11,  1,  2,  9,  2, 11,  9, -1, -1, -1, -1},
    { 0,  2, 11,  8,  0, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 3,  2, 11, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 2,  3,  8,  2,  8, 10, 10,  8,  9, -1, -1, -1, -1, -1, -1, -1},
    { 9, 10,  2,  0,  9,  2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 2,  3,  8,  2,  8, 10,  0,  1,  8,  1, 10,  8, -1, -1, -1, -1},
    { 1, 10,  2, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 1,  3,  8,  9,  1,  8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  9,  1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    { 0,  3,  8, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1},
    {-1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1}
};

// Cube corner offsets (dx, dy, dz) for corners 0-7.
static const int corner_offsets[8][3] = {
    {0,0,0}, {1,0,0}, {1,1,0}, {0,1,0},
    {0,0,1}, {1,0,1}, {1,1,1}, {0,1,1}
};

// Each edge connects two corners.
static const int edge_corners[12][2] = {
    {0,1}, {1,2}, {2,3}, {3,0},
    {4,5}, {5,6}, {6,7}, {7,4},
    {0,4}, {1,5}, {2,6}, {3,7}
};

static glm::vec3 interpolate_vertex(const glm::vec3& p0, const glm::vec3& p1,
                                     float v0, float v1, float iso) {
    float t = (v1 - v0 != 0.0f) ? (iso - v0) / (v1 - v0) : 0.5f;
    t = glm::clamp(t, 0.0f, 1.0f);
    return p0 + t * (p1 - p0);
}

static glm::vec3 compute_normal(const MCGrid& grid, const glm::vec3& p) {
    glm::vec3 cs = grid.cell_size;
    auto sample = [&](const glm::vec3& pos) -> float {
        glm::vec3 f = (pos - grid.origin) / cs;
        int ix = glm::clamp(static_cast<int>(f.x), 0, grid.resolution.x - 1);
        int iy = glm::clamp(static_cast<int>(f.y), 0, grid.resolution.y - 1);
        int iz = glm::clamp(static_cast<int>(f.z), 0, grid.resolution.z - 1);
        return grid.values[grid.index(ix, iy, iz)];
    };

    float dx = cs.x;
    float dy = cs.y;
    float dz = cs.z;
    glm::vec3 n;
    n.x = sample(p + glm::vec3(dx,0,0)) - sample(p - glm::vec3(dx,0,0));
    n.y = sample(p + glm::vec3(0,dy,0)) - sample(p - glm::vec3(0,dy,0));
    n.z = sample(p + glm::vec3(0,0,dz)) - sample(p - glm::vec3(0,0,dz));
    float len = glm::length(n);
    return len > 1e-10f ? -n / len : glm::vec3(0.0f, 1.0f, 0.0f);
}

void marching_cubes(const MCGrid& grid, float iso_value, MCMesh& out) {
    out.clear();

    int nx = grid.resolution.x - 1;
    int ny = grid.resolution.y - 1;
    int nz = grid.resolution.z - 1;
    if (nx <= 0 || ny <= 0 || nz <= 0) return;

    // Edge deduplication: key = edge ID, value = vertex index.
    // Edge ID encodes the two grid vertex indices.
    std::unordered_map<uint64_t, uint32_t> edge_to_vertex;
    edge_to_vertex.reserve(nx * ny * 4); // rough estimate

    auto make_edge_key = [&](uint32_t v0, uint32_t v1) -> uint64_t {
        if (v0 > v1) std::swap(v0, v1);
        return (static_cast<uint64_t>(v0) << 32) | v1;
    };

    for (int iz = 0; iz < nz; ++iz) {
        for (int iy = 0; iy < ny; ++iy) {
            for (int ix = 0; ix < nx; ++ix) {
                // Read 8 corner values
                float corners[8];
                uint32_t corner_indices[8];
                for (int c = 0; c < 8; ++c) {
                    int cx = ix + corner_offsets[c][0];
                    int cy = iy + corner_offsets[c][1];
                    int cz = iz + corner_offsets[c][2];
                    corner_indices[c] = grid.index(cx, cy, cz);
                    corners[c] = grid.values[corner_indices[c]];
                }

                // Classify cube
                int cube_index = 0;
                for (int c = 0; c < 8; ++c) {
                    if (corners[c] >= iso_value) cube_index |= (1 << c);
                }

                uint16_t edges = edge_table[cube_index];
                if (edges == 0) continue;

                // Find or create vertices on intersected edges
                uint32_t edge_verts[12];
                for (int e = 0; e < 12; ++e) {
                    if (!(edges & (1 << e))) continue;

                    int c0 = edge_corners[e][0];
                    int c1 = edge_corners[e][1];
                    uint64_t key = make_edge_key(corner_indices[c0], corner_indices[c1]);

                    auto it = edge_to_vertex.find(key);
                    if (it != edge_to_vertex.end()) {
                        edge_verts[e] = it->second;
                    } else {
                        glm::vec3 p0 = grid.position(
                            ix + corner_offsets[c0][0],
                            iy + corner_offsets[c0][1],
                            iz + corner_offsets[c0][2]);
                        glm::vec3 p1 = grid.position(
                            ix + corner_offsets[c1][0],
                            iy + corner_offsets[c1][1],
                            iz + corner_offsets[c1][2]);

                        glm::vec3 v = interpolate_vertex(p0, p1, corners[c0], corners[c1], iso_value);
                        glm::vec3 n = compute_normal(grid, v);

                        uint32_t idx = static_cast<uint32_t>(out.vertices.size());
                        out.vertices.push_back(v);
                        out.normals.push_back(n);
                        edge_to_vertex[key] = idx;
                        edge_verts[e] = idx;
                    }
                }

                // Emit triangles
                for (int t = 0; tri_table[cube_index][t] != -1; t += 3) {
                    out.indices.push_back(edge_verts[tri_table[cube_index][t]]);
                    out.indices.push_back(edge_verts[tri_table[cube_index][t + 1]]);
                    out.indices.push_back(edge_verts[tri_table[cube_index][t + 2]]);
                }
            }
        }
    }
}

static void recompute_normals(MCMesh& mesh);

// ---------------------------------------------------------------------------
// MeshAdjacency — flat CSR adjacency (one allocation, cache-friendly)
// ---------------------------------------------------------------------------
void MeshAdjacency::build(const MCMesh& mesh) {
    uint32_t nv = static_cast<uint32_t>(mesh.vertices.size());
    offsets.assign(nv + 1, 0);

    // Count neighbors per vertex (2 per triangle edge)
    for (size_t i = 0; i < mesh.indices.size(); i += 3) {
        uint32_t a = mesh.indices[i], b = mesh.indices[i+1], c = mesh.indices[i+2];
        offsets[a] += 2; offsets[b] += 2; offsets[c] += 2;
    }

    // Prefix sum
    uint32_t total = 0;
    for (uint32_t i = 0; i <= nv; ++i) {
        uint32_t cnt = offsets[i];
        offsets[i] = total;
        total += cnt;
    }
    data.resize(total);

    // Fill (use offsets as write cursors, then restore)
    std::vector<uint32_t> cursor(offsets.begin(), offsets.begin() + nv);
    for (size_t i = 0; i < mesh.indices.size(); i += 3) {
        uint32_t a = mesh.indices[i], b = mesh.indices[i+1], c = mesh.indices[i+2];
        data[cursor[a]++] = b; data[cursor[a]++] = c;
        data[cursor[b]++] = a; data[cursor[b]++] = c;
        data[cursor[c]++] = a; data[cursor[c]++] = b;
    }
}

void smooth_mesh(MCMesh& mesh, int iterations, float lambda) {
    if (mesh.vertices.empty() || mesh.indices.empty()) return;

    uint32_t nv = static_cast<uint32_t>(mesh.vertices.size());
    MeshAdjacency adj;
    adj.build(mesh);

    std::vector<glm::vec3> smoothed(nv);

    for (int iter = 0; iter < iterations; ++iter) {
        for (uint32_t i = 0; i < nv; ++i) {
            uint32_t cnt = adj.count(i);
            if (cnt == 0) { smoothed[i] = mesh.vertices[i]; continue; }
            glm::vec3 avg(0.0f);
            const uint32_t* nbrs = adj.neighbors(i);
            for (uint32_t k = 0; k < cnt; ++k) avg += mesh.vertices[nbrs[k]];
            avg /= static_cast<float>(cnt);
            smoothed[i] = mesh.vertices[i] + lambda * (avg - mesh.vertices[i]);
        }
        mesh.vertices = smoothed;
    }

    recompute_normals(mesh);
}

/// Recompute per-vertex normals from face normals (area-weighted).
static void recompute_normals(MCMesh& mesh) {
    uint32_t nv = static_cast<uint32_t>(mesh.vertices.size());
    std::fill(mesh.normals.begin(), mesh.normals.end(), glm::vec3(0.0f));
    for (size_t i = 0; i < mesh.indices.size(); i += 3) {
        uint32_t a = mesh.indices[i], b = mesh.indices[i+1], c = mesh.indices[i+2];
        glm::vec3 e1 = mesh.vertices[b] - mesh.vertices[a];
        glm::vec3 e2 = mesh.vertices[c] - mesh.vertices[a];
        glm::vec3 fn = glm::cross(e1, e2);
        mesh.normals[a] += fn;
        mesh.normals[b] += fn;
        mesh.normals[c] += fn;
    }
    for (uint32_t i = 0; i < nv; ++i) {
        float len = glm::length(mesh.normals[i]);
        if (len > 1e-10f) mesh.normals[i] /= len;
        else mesh.normals[i] = glm::vec3(0.0f, 1.0f, 0.0f);
    }
}

std::vector<bool> clamp_mesh_to_container(MCMesh& mesh, const SDF& sdf, float margin) {
    uint32_t nv = static_cast<uint32_t>(mesh.vertices.size());
    std::vector<bool> pinned(nv, false);
    if (nv == 0) return pinned;

    for (uint32_t i = 0; i < nv; ++i) {
        glm::vec3& v = mesh.vertices[i];
        float d = sdf.sample(v);
        float wall_dist = -d;

        if (d >= 0.0f || wall_dist < margin) {
            glm::vec3 grad = sdf.gradient(v);
            float glen = glm::length(grad);
            if (glen > 1e-8f) {
                v -= d * (grad / glen);
            }
            pinned[i] = true;
        }
    }
    return pinned;
}

std::vector<bool> clip_mesh_to_container(MCMesh& mesh, const SDF& sdf) {
    if (mesh.vertices.empty() || mesh.indices.empty()) {
        return std::vector<bool>(mesh.vertices.size(), false);
    }

    // Evaluate SDF at all existing vertices
    uint32_t nv = static_cast<uint32_t>(mesh.vertices.size());
    std::vector<float> sdf_vals(nv);
    for (uint32_t i = 0; i < nv; ++i) {
        sdf_vals[i] = sdf.sample(mesh.vertices[i]);
    }

    // Build output mesh
    std::vector<glm::vec3> out_verts = mesh.vertices;
    std::vector<uint32_t> out_indices;
    std::vector<bool> pinned(nv, false);
    out_indices.reserve(mesh.indices.size());

    // Cache for edge intersection vertices: edge_key -> new vertex index
    std::unordered_map<uint64_t, uint32_t> edge_cache;
    auto edge_key = [](uint32_t a, uint32_t b) -> uint64_t {
        if (a > b) std::swap(a, b);
        return (static_cast<uint64_t>(a) << 32) | b;
    };

    // Find or create the intersection vertex on an edge crossing SDF=0
    auto get_intersection = [&](uint32_t a, uint32_t b) -> uint32_t {
        uint64_t key = edge_key(a, b);
        auto it = edge_cache.find(key);
        if (it != edge_cache.end()) return it->second;

        float da = sdf_vals[a];
        float db = sdf_vals[b];
        float t = da / (da - db);  // linear interpolation to SDF=0
        t = std::clamp(t, 0.001f, 0.999f);

        uint32_t idx = static_cast<uint32_t>(out_verts.size());
        out_verts.push_back(out_verts[a] + t * (out_verts[b] - out_verts[a]));
        sdf_vals.push_back(0.0f);
        pinned.push_back(true);  // on the container wall
        edge_cache[key] = idx;
        return idx;
    };

    // Process each triangle
    uint32_t ntris = static_cast<uint32_t>(mesh.indices.size()) / 3;
    for (uint32_t t = 0; t < ntris; ++t) {
        uint32_t idx[3] = {mesh.indices[t*3], mesh.indices[t*3+1], mesh.indices[t*3+2]};
        bool inside[3];
        int num_inside = 0;
        for (int k = 0; k < 3; ++k) {
            inside[k] = (sdf_vals[idx[k]] < 0.0f);
            if (inside[k]) num_inside++;
        }

        if (num_inside == 3) {
            // All inside — keep triangle as-is
            out_indices.push_back(idx[0]);
            out_indices.push_back(idx[1]);
            out_indices.push_back(idx[2]);
        } else if (num_inside == 0) {
            // All outside — discard
        } else if (num_inside == 1) {
            // One vertex inside, two outside → one clipped triangle
            // Find the inside vertex
            int in_k = 0;
            for (int k = 0; k < 3; ++k) if (inside[k]) { in_k = k; break; }
            int out_k1 = (in_k + 1) % 3;
            int out_k2 = (in_k + 2) % 3;

            uint32_t v_in = idx[in_k];
            uint32_t v_cross1 = get_intersection(idx[in_k], idx[out_k1]);
            uint32_t v_cross2 = get_intersection(idx[in_k], idx[out_k2]);

            out_indices.push_back(v_in);
            out_indices.push_back(v_cross1);
            out_indices.push_back(v_cross2);
        } else {
            // Two vertices inside, one outside → two clipped triangles (quad)
            int out_k = 0;
            for (int k = 0; k < 3; ++k) if (!inside[k]) { out_k = k; break; }
            int in_k1 = (out_k + 1) % 3;
            int in_k2 = (out_k + 2) % 3;

            uint32_t v_in1 = idx[in_k1];
            uint32_t v_in2 = idx[in_k2];
            uint32_t v_cross1 = get_intersection(idx[out_k], idx[in_k1]);
            uint32_t v_cross2 = get_intersection(idx[out_k], idx[in_k2]);

            // Quad (v_in1, v_in2, v_cross2, v_cross1) → 2 triangles
            out_indices.push_back(v_in1);
            out_indices.push_back(v_in2);
            out_indices.push_back(v_cross2);

            out_indices.push_back(v_in1);
            out_indices.push_back(v_cross2);
            out_indices.push_back(v_cross1);
        }
    }

    mesh.vertices = std::move(out_verts);
    mesh.indices = std::move(out_indices);
    mesh.normals.resize(mesh.vertices.size(), glm::vec3(0.0f));
    recompute_normals(mesh);

    return pinned;
}

void smooth_crease_on_surface(MCMesh& mesh, const std::vector<bool>& pinned,
                               const SDF& sdf, int iterations) {
    if (mesh.vertices.empty() || mesh.indices.empty()) return;

    uint32_t nv = static_cast<uint32_t>(mesh.vertices.size());
    MeshAdjacency adj;
    adj.build(mesh);

    std::vector<glm::vec3> smoothed(nv);

    for (int iter = 0; iter < iterations; ++iter) {
        for (uint32_t i = 0; i < nv; ++i) {
            if (!pinned[i] || adj.count(i) == 0) {
                smoothed[i] = mesh.vertices[i];
                continue;
            }

            // Average only with other pinned neighbors (stay on the crease)
            glm::vec3 avg(0.0f);
            int cnt = 0;
            const uint32_t* nbrs = adj.neighbors(i);
            uint32_t nc = adj.count(i);
            for (uint32_t k = 0; k < nc; ++k) {
                uint32_t j = nbrs[k];
                if (j < pinned.size() && pinned[j]) {
                    avg += mesh.vertices[j];
                    cnt++;
                }
            }
            if (cnt == 0) {
                smoothed[i] = mesh.vertices[i];
                continue;
            }
            avg /= static_cast<float>(cnt);
            smoothed[i] = avg;
        }

        // Reproject onto container surface (SDF=0) — only every 3rd
        // iteration.  The SDF gradient query is expensive (~6 trilinear
        // interpolations each), and vertices move little per iteration.
        if (iter % 3 == 0 || iter == iterations - 1) {
            for (uint32_t i = 0; i < nv; ++i) {
                if (!pinned[i]) continue;
                float d = sdf.sample(smoothed[i]);
                if (std::abs(d) > 1e-6f) {
                    glm::vec3 grad = sdf.gradient(smoothed[i]);
                    float glen = glm::length(grad);
                    if (glen > 1e-8f) {
                        smoothed[i] -= d * (grad / glen);
                    }
                }
            }
        }

        mesh.vertices = smoothed;
    }
}

void fix_crease_boundary(MCMesh& mesh, std::vector<bool>& pinned) {
    if (mesh.vertices.empty() || mesh.indices.empty()) return;

    uint32_t nv = static_cast<uint32_t>(mesh.vertices.size());
    MeshAdjacency adj;
    adj.build(mesh);

    for (uint32_t i = 0; i < nv; ++i) {
        if (pinned[i]) continue;

        glm::vec3 pinned_avg(0.0f);
        int pinned_count = 0;
        const uint32_t* nbrs = adj.neighbors(i);
        uint32_t nc = adj.count(i);
        for (uint32_t k = 0; k < nc; ++k) {
            uint32_t j = nbrs[k];
            if (pinned[j]) {
                pinned_avg += mesh.vertices[j];
                pinned_count++;
            }
        }

        if (pinned_count > 0) {
            pinned_avg /= static_cast<float>(pinned_count);
            mesh.vertices[i] = glm::mix(mesh.vertices[i], pinned_avg, 0.5f);
            pinned[i] = true;
        }
    }
}

void subdivide_mesh(MCMesh& mesh, std::vector<bool>* pinned) {
    if (mesh.vertices.empty() || mesh.indices.empty()) return;

    uint32_t nv = static_cast<uint32_t>(mesh.vertices.size());
    uint32_t nt = static_cast<uint32_t>(mesh.indices.size()) / 3;

    std::unordered_map<uint64_t, uint32_t> edge_map;
    auto edge_key = [](uint32_t a, uint32_t b) -> uint64_t {
        if (a > b) std::swap(a, b);
        return (static_cast<uint64_t>(a) << 32) | b;
    };

    std::vector<glm::vec3> new_verts = mesh.vertices;
    std::vector<uint32_t> new_indices;
    new_indices.reserve(nt * 12);

    auto get_midpoint = [&](uint32_t a, uint32_t b) -> uint32_t {
        uint64_t key = edge_key(a, b);
        auto it = edge_map.find(key);
        if (it != edge_map.end()) return it->second;
        uint32_t mid = static_cast<uint32_t>(new_verts.size());
        new_verts.push_back(0.5f * (new_verts[a] + new_verts[b]));
        // Midpoint between two pinned vertices is also pinned (on the wall)
        if (pinned) {
            bool both_pinned = (a < pinned->size() && (*pinned)[a]) &&
                               (b < pinned->size() && (*pinned)[b]);
            pinned->push_back(both_pinned);
        }
        edge_map[key] = mid;
        return mid;
    };

    for (uint32_t t = 0; t < nt; ++t) {
        uint32_t a = mesh.indices[t * 3];
        uint32_t b = mesh.indices[t * 3 + 1];
        uint32_t c = mesh.indices[t * 3 + 2];

        uint32_t ab = get_midpoint(a, b);
        uint32_t bc = get_midpoint(b, c);
        uint32_t ca = get_midpoint(c, a);

        new_indices.push_back(a);  new_indices.push_back(ab); new_indices.push_back(ca);
        new_indices.push_back(ab); new_indices.push_back(b);  new_indices.push_back(bc);
        new_indices.push_back(ca); new_indices.push_back(bc); new_indices.push_back(c);
        new_indices.push_back(ab); new_indices.push_back(bc); new_indices.push_back(ca);
    }

    mesh.vertices = std::move(new_verts);
    mesh.indices = std::move(new_indices);
    mesh.normals.resize(mesh.vertices.size(), glm::vec3(0.0f));
}

void smooth_mesh_free(MCMesh& mesh, const std::vector<bool>& pinned,
                      int iterations, float lambda) {
    if (mesh.vertices.empty() || mesh.indices.empty()) return;

    uint32_t nv = static_cast<uint32_t>(mesh.vertices.size());
    MeshAdjacency adj;
    adj.build(mesh);

    std::vector<glm::vec3> smoothed(nv);

    for (int iter = 0; iter < iterations; ++iter) {
        for (uint32_t i = 0; i < nv; ++i) {
            if (pinned[i] || adj.count(i) == 0) {
                smoothed[i] = mesh.vertices[i];
                continue;
            }
            glm::vec3 avg(0.0f);
            const uint32_t* nbrs = adj.neighbors(i);
            uint32_t cnt = adj.count(i);
            for (uint32_t k = 0; k < cnt; ++k) avg += mesh.vertices[nbrs[k]];
            avg /= static_cast<float>(cnt);
            smoothed[i] = avg;
        }
        mesh.vertices = smoothed;
    }

    recompute_normals(mesh);
}

} // namespace sloshing
