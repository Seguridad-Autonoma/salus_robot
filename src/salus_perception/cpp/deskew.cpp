// Inputs are already in base coordinates, including the rigid sensor offset.
// Poses are (relative seconds, x, y, unwrapped yaw) in the continuous odom frame.
#include <algorithm>
#include <cmath>

extern "C" void deskew(double *xyz, const double *times, int n,
                       const double *poses, int count) {
    const double *p = poses;
    const double *last = poses + 4 * (count - 1);
    const double c0 = std::cos(p[3]), s0 = std::sin(p[3]);
    for (int i = 0; i < n; ++i, xyz += 3) {
        const double t = std::min(times[i], last[0]);
        // Neighboring packets can overlap slightly on the host clock.
        while (p > poses && p[0] > t) p -= 4;
        while (p + 4 < last && p[4] < t) p += 4;
        const double f = (t - p[0]) / (p[4] - p[0]);
        const double dx = p[1] + f * (p[5] - p[1]) - poses[1];
        const double dy = p[2] + f * (p[6] - p[2]) - poses[2];
        const double a = p[3] + f * (p[7] - p[3]) - poses[3];
        const double c = std::cos(a), s = std::sin(a);
        const double x = xyz[0], y = xyz[1];
        xyz[0] = c*x - s*y + c0*dx + s0*dy;
        xyz[1] = s*x + c*y - s0*dx + c0*dy;
    }
}
