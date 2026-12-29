#pragma once
#include "rig.hpp"
#include <memory>
namespace leg {
class Viewport {
public:
    Viewport();
    ~Viewport();
    void draw(const Config& config, Vec q, Vec measured, Vec target, Vec centre, bool show_measured,
              bool reachable, bool workspace, int pattern_kind, double period, double amplitude, double lift);
private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};
}
