// Simulated-annealing placer for PID_Board_Mini.  Input/output are plain text written/read by place.py.
// cost = weighted half-perimeter wirelength + pin-to-pin "near" terms (decoupling) + overlap / keepout penalties
#include <cstdio>
#include <cmath>
#include <vector>
#include <array>
#include <random>
#include <algorithm>
#include <cstdlib>
using namespace std;
struct Pad { int net; double x, y; };
struct Part { double bx0, by0, bx1, by1; double zx0, zy0, zx1, zy1; bool fixed; vector<Pad> pads; vector<int> nets, near; };
struct Pos { double x, y; int r; };
struct Near { int a, pa, b, pb; double w; };
static const int CS[4] = {1, 0, -1, 0}, SN[4] = {0, 1, 0, -1};
int N, NN, NK, NR; double HW, HH;
vector<Part> P; vector<Pos> X; vector<double> W; vector<vector<pair<int,int>>> net; vector<Near> K; vector<array<double,4>> R;
vector<double> netc;
static inline void rot(double x, double y, int r, double& ox, double& oy) { ox = x * CS[r] + y * SN[r]; oy = -x * SN[r] + y * CS[r]; }
struct Box { double x0, y0, x1, y1; };
Box box(int i, const Pos& p) {
    double a, b, c, d; rot(P[i].bx0, P[i].by0, p.r, a, b); rot(P[i].bx1, P[i].by1, p.r, c, d);
    return {p.x + min(a, c), p.y + min(b, d), p.x + max(a, c), p.y + max(b, d)};
}
double ov(const Box& a, const Box& b) {
    double w = min(a.x1, b.x1) - max(a.x0, b.x0), h = min(a.y1, b.y1) - max(a.y0, b.y0);
    return (w > 0 && h > 0) ? w * h + 0.6 * min(w, h) : 0;
}
vector<Box> B;
double partOv(int i, int skip = -1) {
    double s = 0; const Box& b = B[i];
    for (int j = 0; j < N; j++) if (j != i && j != skip) s += ov(b, B[j]);
    if (!P[i].fixed) {
        for (auto& r : R) s += ov(b, {r[0], r[1], r[2], r[3]});
        const Part& q = P[i]; double o = max(0., q.zx0 - b.x0) + max(0., b.x1 - q.zx1) + max(0., q.zy0 - b.y0) + max(0., b.y1 - q.zy1);
        s += 4 * o;
    }
    return s;
}
double netCost(int n) {
    double a = 1e9, b = -1e9, c = 1e9, d = -1e9;
    for (auto& q : net[n]) { double ox, oy; const Pad& p = P[q.first].pads[q.second]; rot(p.x, p.y, X[q.first].r, ox, oy); ox += X[q.first].x; oy += X[q.first].y; a = min(a, ox); b = max(b, ox); c = min(c, oy); d = max(d, oy); }
    double f = net[n].size() > 3 ? 1 + 0.06 * (net[n].size() - 3) : 1;
    return W[n] * f * (b - a + d - c);
}
double nearCost(int k) {
    double ax, ay, bx, by; const Near& q = K[k];
    rot(P[q.a].pads[q.pa].x, P[q.a].pads[q.pa].y, X[q.a].r, ax, ay); rot(P[q.b].pads[q.pb].x, P[q.b].pads[q.pb].y, X[q.b].r, bx, by);
    return q.w * (fabs(ax + X[q.a].x - bx - X[q.b].x) + fabs(ay + X[q.a].y - by - X[q.b].y));
}
int main(int c, char** v) {
    FILE* f = fopen(v[1], "r"); unsigned seed = atoi(v[3]); double secsteps = atof(v[4]); double T0 = c > 5 ? atof(v[5]) : 12;
    if (fscanf(f, "%d %d %d %d %lf %lf", &N, &NN, &NK, &NR, &HW, &HH) != 6) return 1;
    P.resize(N); X.resize(N); W.resize(NN); net.resize(NN); K.resize(NK); R.resize(NR); B.resize(N);
    for (auto& w : W) if (fscanf(f, "%lf", &w) != 1) return 1;
    for (int i = 0; i < N; i++) {
        int fx, np; if (fscanf(f, "%lf %lf %lf %lf %lf %lf %lf %lf %d %lf %lf %d %d", &P[i].bx0, &P[i].by0, &P[i].bx1, &P[i].by1, &P[i].zx0, &P[i].zy0, &P[i].zx1, &P[i].zy1, &fx, &X[i].x, &X[i].y, &X[i].r, &np) != 13) return 1;
        P[i].fixed = fx; P[i].pads.resize(np);
        for (int k = 0; k < np; k++) { auto& p = P[i].pads[k]; if (fscanf(f, "%d %lf %lf", &p.net, &p.x, &p.y) != 3) return 1; if (p.net >= 0 && W[p.net] > 0) { net[p.net].push_back({i, k}); P[i].nets.push_back(p.net); } }
        sort(P[i].nets.begin(), P[i].nets.end()); P[i].nets.erase(unique(P[i].nets.begin(), P[i].nets.end()), P[i].nets.end());
    }
    for (int k = 0; k < NK; k++) { auto& q = K[k]; if (fscanf(f, "%d %d %d %d %lf", &q.a, &q.pa, &q.b, &q.pb, &q.w) != 5) return 1; P[q.a].near.push_back(k); if (q.b != q.a) P[q.b].near.push_back(k); }
    for (auto& r : R) if (fscanf(f, "%lf %lf %lf %lf", &r[0], &r[1], &r[2], &r[3]) != 4) return 1;
    fclose(f);
    for (int i = 0; i < N; i++) B[i] = box(i, X[i]);
    netc.resize(NN); for (int n = 0; n < NN; n++) netc[n] = net[n].size() > 1 ? netCost(n) : 0;
    vector<double> kc(NK); for (int k = 0; k < NK; k++) kc[k] = nearCost(k);
    vector<int> M; for (int i = 0; i < N; i++) if (!P[i].fixed) M.push_back(i);
    mt19937 g(seed); uniform_real_distribution<double> U(0, 1); normal_distribution<double> G(0, 1);
    long steps = (long)(secsteps * 1e6); const double T1 = 0.02;
    vector<pair<int,double>> sn, sk;
    for (long s = 0; s < steps; s++) {
        double t = (double)s / steps, T = T0 * pow(T1 / T0, t), lam = 2 + 60 * t * t, rad = max(0.15, 16 * pow(1 - t, 2) * (T0 > 5 ? 1 : .3));
        int i = M[(int)(U(g) * M.size())], j = -1; Pos oi = X[i], oj{}; Box bi = B[i], bj{};
        double u = U(g);
        if (u < 0.72) { X[i].x += G(g) * rad; X[i].y += G(g) * rad; if (U(g) < 0.1) X[i].r = (int)(U(g) * 4); }
        else if (u < 0.84) X[i].r = (X[i].r + 1 + (int)(U(g) * 3)) & 3;
        else { j = M[(int)(U(g) * M.size())]; if (j == i) continue; oj = X[j]; bj = B[j]; swap(X[i].x, X[j].x); swap(X[i].y, X[j].y); if (U(g) < 0.5) swap(X[i].r, X[j].r); }
        double o0 = partOv(i) + (j >= 0 ? partOv(j, i) : 0);
        B[i] = box(i, X[i]); if (j >= 0) B[j] = box(j, X[j]);
        double d = lam * (partOv(i) + (j >= 0 ? partOv(j, i) : 0) - o0);
        sn.clear(); sk.clear();
        auto upd = [&](int q) {
            for (int n : P[q].nets) if (net[n].size() > 1) { bool seen = false; for (auto& z : sn) seen |= z.first == n; if (seen) continue; sn.push_back({n, netc[n]}); double nc = netCost(n); d += nc - netc[n]; netc[n] = nc; }
            for (int k : P[q].near) { bool seen = false; for (auto& z : sk) seen |= z.first == k; if (seen) continue; sk.push_back({k, kc[k]}); double nc = nearCost(k); d += nc - kc[k]; kc[k] = nc; }
        };
        upd(i); if (j >= 0) upd(j);
        if (d > 0 && U(g) >= exp(-d / T)) {
            X[i] = oi; B[i] = bi; if (j >= 0) { X[j] = oj; B[j] = bj; }
            for (auto& z : sn) netc[z.first] = z.second; for (auto& z : sk) kc[z.first] = z.second;
        }
    }
    double wl = 0, nc = 0, o = 0; for (double q : netc) wl += q; for (double q : kc) nc += q; for (int i : M) o += partOv(i);
    f = fopen(v[2], "w"); fprintf(f, "%.3f %.3f %.4f\n", wl, nc, o);
    for (int i = 0; i < N; i++) fprintf(f, "%.4f %.4f %d\n", X[i].x, X[i].y, X[i].r); fclose(f);
    printf("seed %u wire %.1f near %.1f overlap %.3f total %.1f\n", seed, wl, nc, o, wl + nc + 50 * o);
}
