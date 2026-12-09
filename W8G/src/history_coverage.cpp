#include "history_coverage.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>
#include <stdexcept>

namespace cover::history {
namespace {

bool inside_work_area(const std::vector<Point>& polygon, Point p) {
    bool inside = false;
    for (size_t i = 0, j = polygon.size() - 1; i < polygon.size(); j = i++) {
        const auto& a = polygon[i];
        const auto& b = polygon[j];
        if ((a.y > p.y) != (b.y > p.y) &&
            p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) {
            inside = !inside;
        }
    }
    return inside;
}

int clipped_cell(double position, int count) {
    return static_cast<int>(std::clamp(std::floor(position), 0., double(count - 1)));
}

} // namespace

BrushGrid::BrushGrid(const Scene& scene, const std::vector<uint8_t>& mask,
                     const std::vector<Point>& work_area, double brush_width)
    : origin_x_(scene.field.origin_x), origin_y_(scene.field.origin_y),
      resolution_(scene.field.resolution), width_(brush_width) {
    const auto& field = scene.field;
    if (field.rows <= 0 || field.cols <= 0 || mask.size() != field.occupancy.size() ||
        mask.size() != static_cast<size_t>(field.rows) * field.cols || work_area.size() < 3 ||
        !(resolution_ > 0.) || !std::isfinite(resolution_) ||
        !(width_ > 0.) || !std::isfinite(width_) || scene.stations.empty() ||
        !std::isfinite(origin_x_) || !std::isfinite(origin_y_) ||
        !std::isfinite(scene.start.x) || !std::isfinite(scene.start.y)) {
        throw std::invalid_argument("invalid cleaning grid geometry");
    }
    for (const auto& p : work_area) {
        if (!std::isfinite(p.x) || !std::isfinite(p.y)) {
            throw std::invalid_argument("nonfinite work-area vertex");
        }
    }

    const double reach = scene.stations.back() + std::abs(scene.brush_forward) + width_ * .5 + 2.;
    if (!(reach > 0.) || !std::isfinite(reach)) {
        throw std::invalid_argument("invalid cleaning horizon");
    }
    x0_ = clipped_cell((scene.start.x - reach - origin_x_) / resolution_, field.cols);
    y0_ = clipped_cell((scene.start.y - reach - origin_y_) / resolution_, field.rows);
    cols_ = clipped_cell((scene.start.x + reach - origin_x_) / resolution_, field.cols) - x0_ + 1;
    rows_ = clipped_cell((scene.start.y + reach - origin_y_) / resolution_, field.rows) - y0_ + 1;
    const size_t cells = static_cast<size_t>(cols_) * rows_;
    if (cells > static_cast<size_t>(std::numeric_limits<int>::max())) {
        throw std::length_error("local cleaning grid exceeds cell index range");
    }
    flags_.resize(cells);
    for (int y = 0; y < rows_; ++y) {
        for (int x = 0; x < cols_; ++x) {
            const size_t global = static_cast<size_t>(y0_ + y) * field.cols + x0_ + x;
            const Point center{origin_x_ + (x + x0_ + .5) * resolution_,
                               origin_y_ + (y + y0_ + .5) * resolution_};
            if (!field.occupancy[global] && inside_work_area(work_area, center)) {
                flags_[y * cols_ + x] = mask[global] ? 2 : 1;
            }
        }
    }
}

int BrushGrid::index(Point p) const {
    const double x = std::floor((p.x - origin_x_) / resolution_) - x0_;
    const double y = std::floor((p.y - origin_y_) / resolution_) - y0_;
    if (!(x >= 0 && x < cols_ && y >= 0 && y < rows_)) {
        return -1;
    }
    return static_cast<int>(y) * cols_ + static_cast<int>(x);
}

BrushGrid load_brush_grid(const Scene& scene, const std::filesystem::path& descriptor) {
    std::ifstream input(descriptor);
    if (!input) {
        throw std::runtime_error("cannot open cleaning grid descriptor");
    }
    nlohmann::json spec;
    input >> spec;
    if (spec.at("row_order") != "bottom_up" || spec.at("rows") != scene.field.rows ||
        spec.at("cols") != scene.field.cols) {
        throw std::invalid_argument("mask/obstacle registration mismatch");
    }
    const auto filename = descriptor.parent_path() / spec.at("file").get<std::string>();
    std::ifstream stream(filename, std::ios::binary);
    if (!stream) {
        throw std::runtime_error("cannot open cleaning mask");
    }
    std::vector<uint8_t> mask(scene.field.occupancy.size());
    const auto bytes = static_cast<std::streamsize>(mask.size());
    if (!stream.read(reinterpret_cast<char*>(mask.data()), bytes) ||
        stream.peek() != std::char_traits<char>::eof() || stream.bad()) {
        throw std::invalid_argument("cleaning mask must have exactly one byte per grid cell");
    }
    std::vector<Point> work_area;
    for (const auto& p : spec.at("work_polygon")) {
        work_area.push_back({p.at(0), p.at(1)});
    }
    return BrushGrid(scene, mask, work_area, spec.at("brush_width_m"));
}

} // namespace cover::history
