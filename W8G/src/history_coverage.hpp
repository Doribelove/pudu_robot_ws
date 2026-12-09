#pragma once

#include "cover_cost.hpp"
#include <filesystem>

namespace cover::history {

// Current-frame work-area and cleaning state, registered to the obstacle grid.
class BrushGrid {
public:
    BrushGrid(const Scene& scene, const std::vector<uint8_t>& mask,
              const std::vector<Point>& work_area, double brush_width);

    int index(Point world) const;
    bool in_work(int cell) const { return cell >= 0 && flags_.at(cell) != 0; }
    bool old(int cell) const { return flags_.at(cell) == 2; }
    double width() const { return width_; }

private:
    double origin_x_, origin_y_, resolution_, width_;
    int x0_, y0_, cols_, rows_;
    // 0 outside the work area or occupied, 1 uncleaned, 2 already cleaned.
    std::vector<uint8_t> flags_;
};

BrushGrid load_brush_grid(const Scene& scene, const std::filesystem::path& descriptor);

} // namespace cover::history
