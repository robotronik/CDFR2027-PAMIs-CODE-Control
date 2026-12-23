// The .cpp, not the header: the display also needs the grid and the objects
#include "path.cpp"

// Same layout as RawTable in brain.rs
struct Table {
    const uint8_t* costs;
    size_t lines;
    size_t columns;
    const Box* quarries;
    size_t quarryCount;
    float halfWidth;
    float halfLength;
    float robotRadius;
    uint8_t blocked;
};

extern "C" Table brainTable() {
    static const Grid grid = createGrid();
    return {grid[0].data(),   GRID_LINES,        GRID_COLUMNS, QUARRIES, std::size(QUARRIES),
            TABLE_HALF_WIDTH, TABLE_HALF_LENGTH, ROBOT_RADIUS, BLOCKED};
}

// Writes up to maxPoints and returns how many. 0: no path
extern "C" size_t brainPlan(const Pose* pose, const Pose* goal, Pose* points, size_t maxPoints) {
    std::vector<Pose> path = planPath(*pose, *goal).points;
    size_t count = std::min(path.size(), maxPoints);
    std::copy_n(path.begin(), count, points);
    return count;
}
