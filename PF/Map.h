#ifndef EXTENDED_MAP_HPP
#define EXTENDED_MAP_HPP

#include <vector>
#include <cstdint>
#include <cmath>

struct Grid_idx
{
    Grid_idx(int c, int r) : col(c), row(r) {}
    int col;
    int row;
};

struct Landmark {
    int id;
    double x;
    double y;
};

struct OccupancyMap {
    OccupancyMap(int w, int h, double res) : width(w), height(h), resolution(res), data(w*h, 0) {}
    int width;
    int height;
    double resolution;
    double origin_x = 0.0;
    double origin_y = 0.0;
    std::vector<int8_t> data;

    Grid_idx world_to_grid(double x, double y) const {
        int col = floor((x - origin_x)/resolution);
        int row = floor((y - origin_y)/resolution);
        return Grid_idx(col, row);
    }

    bool in_bound(double x, double y) const {
        Grid_idx grid_idx = world_to_grid(x, y);
        return !(grid_idx.col < 0 || grid_idx.col >= width || grid_idx.row < 0 || grid_idx.row >= height);
    }

    bool is_free(double x, double y) const {
        Grid_idx grid_idx = world_to_grid(x, y);
        int idx = grid_idx.row*width + grid_idx.col;
        if(!in_bound(x, y)) return false;
        return data[idx] == 0;
    }
};

#endif