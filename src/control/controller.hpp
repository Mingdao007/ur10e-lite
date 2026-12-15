#pragma once
#include "motion.hpp"

namespace rb {
struct Observation {
    int tick;
    double t;
    Q q, qd;
};

struct Reference {
    Q q;
    double dt;
};

struct ControlOutput {
    Q qd;
};

struct JointTracker {
    ControlOutput step(const Observation& sample, const Reference& next) const {
        return {(next.q - sample.q) / next.dt};
    }
};

using Controller = JointTracker;
}
