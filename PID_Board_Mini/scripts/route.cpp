// Negotiated-congestion (PathFinder) router for a 4-layer board: signals on F.Cu / B.Cu, GND and +5VA on inner planes.
// Plane nets only need each pad joined to a via. Tracks may share space at first; the price of sharing rises until nobody does.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <vector>
#include <queue>
#include <algorithm>
#include <random>
#include <string>
using namespace std;
const double GRID = 0.1, CLR = 0.13, VIA_R = 0.25, HOLE_R = 0.15, H2H = 0.26;
const int NW = 2; const double WID[NW] = {0.15, 0.3};
int NX, NY; double X0, Y0, X1, Y1;
struct Pad { int net; double x, y, w, h; int round, thru; double drill; };   // axis-aligned rectangle or circle
struct Net { int cls, plane; vector<int> pads; };                             // cls 1 = wide
struct Step { int n; unsigned char w; };                                       // node, width index (2 = via at this node)
struct Conn { vector<Step> s; };
vector<Pad> P; vector<Net> N; vector<vector<Conn>> route_;
int S; inline int id(int l, int x, int y) { return (l * NY + y) * NX + x; }
// static legality: -1 free, -2 blocked, >=0 only that net
vector<int> stat[3]; vector<unsigned short> occ[3]; vector<float> hist[3];     // kinds: track 0.15, track 0.3, via (layer 0 only)
vector<vector<pair<int,int>>> disk[3][3];                                       // [occupying kind][probing kind]
void block(int k, int n, int net) { int& s = stat[k][n]; if (s == -1) s = net < 0 ? -2 : net; else if (s != net) s = -2; }
double dist(const Pad& p, double x, double y) {
    if (p.round) return max(0., hypot(x - p.x, y - p.y) - p.w / 2);
    return hypot(max(0., fabs(x - p.x) - p.w / 2), max(0., fabs(y - p.y) - p.h / 2));
}
vector<pair<int,int>> mk(double r) { vector<pair<int,int>> v; int k = (int)(r / GRID) + 1; for (int a = -k; a <= k; a++) for (int b = -k; b <= k; b++) if (hypot(a, b) * GRID < r - 1e-6) v.push_back({a, b}); return v; }
vector<pair<int,int>> D[3][3];
void mark(const Conn& c, int d) {
    for (auto& s : c.s) {
        int l = s.n / (NX * NY), r = s.n % (NX * NY), x = r % NX, y = r / NX;
        for (int k = 0; k < 3; k++) for (auto& q : D[s.w][k]) {
            int a = x + q.first, b = y + q.second; if (a < 0 || b < 0 || a >= NX || b >= NY) continue;
            if (k == 2) occ[2][id(0, a, b)] += d;
            else if (s.w == 2) { occ[k][id(0, a, b)] += d; occ[k][id(1, a, b)] += d; }
            else occ[k][id(l, a, b)] += d;
        }
    }
}
double pres = 0.5;
struct Q { float f; int n; bool operator<(const Q& o) const { return f > o.f; } };
vector<float> g; vector<int> from; vector<unsigned char> how; vector<int> stamp; int st = 0; vector<int> tstamp, tval; int ts = 0;
inline float cost(int k, int n) { return (1 + hist[k][n]) * (1 + pres * occ[k][n]); }
vector<int> padNodes(int p, int l) {
    vector<int> v; const Pad& q = P[p]; int a = max(0, (int)ceil((q.x - q.w / 2 - X0) / GRID)), b = min(NX - 1, (int)floor((q.x + q.w / 2 - X0) / GRID));
    int c = max(0, (int)ceil((q.y - q.h / 2 - Y0) / GRID)), d = min(NY - 1, (int)floor((q.y + q.h / 2 - Y0) / GRID));
    for (int y = c; y <= d; y++) for (int x = a; x <= b; x++) if (dist(q, X0 + x * GRID, Y0 + y * GRID) <= 0 && (min(q.w, q.h) < 0.45 || fabs(X0 + x * GRID - q.x) < q.w / 2 - 0.07) && (min(q.w, q.h) < 0.45 || fabs(Y0 + y * GRID - q.y) < q.h / 2 - 0.07)) v.push_back(id(l, x, y));
    return v;
}
bool routeNet(int n) {
    Net& net = N[n]; vector<Conn> out; vector<int> todo = net.pads; vector<int> tree; bool ok = true;
    if (!net.plane) { int p = todo.back(); todo.pop_back(); for (int l = 0; l < (P[p].thru ? 2 : 1); l++) for (int q : padNodes(p, l)) tree.push_back(q); }
    vector<int> vias;
    while (!todo.empty()) {
        ts++; st++; vector<int> src; int cur = -1;
        if (net.plane) { cur = todo.back(); todo.pop_back(); if (P[cur].thru) continue; src = padNodes(cur, 0); for (int q : tree) { tstamp[q] = ts; tval[q] = -1; } }
        else { src = tree; for (int i = 0; i < (int)todo.size(); i++) for (int l = 0; l < (P[todo[i]].thru ? 2 : 1); l++) for (int q : padNodes(todo[i], l)) { tstamp[q] = ts; tval[q] = i; } }
        auto h = [&](int q) -> float {
            if (net.plane) return 0; int r = q % (NX * NY); double x = X0 + (r % NX) * GRID, y = Y0 + (r / NX) * GRID, b = 1e9;
            for (int i : todo) { double dx = max(0., fabs(x - P[i].x) - P[i].w / 2), dy = max(0., fabs(y - P[i].y) - P[i].h / 2); b = min(b, max(dx, dy) + 0.414 * min(dx, dy)); }
            return b / GRID;
        };
        priority_queue<Q> pq; for (int q : src) { g[q] = 0; stamp[q] = st; from[q] = -1; how[q] = 0; pq.push({h(q), q}); }
        int end = -1; vector<char> dummy;
        while (!pq.empty()) {
            Q t = pq.top(); pq.pop(); int u = t.n; if (t.f > g[u] + h(u) + 1e-3) continue;
            if (tstamp[u] == ts && from[u] != -1) { end = u; break; }
            if (tstamp[u] == ts && net.plane) { end = u; break; }
            int l = u / (NX * NY), r = u % (NX * NY), x = r % NX, y = r / NX;
            if (net.plane && how[u] == 3) { end = u; break; }
            for (int a = -1; a <= 1; a++) for (int b = -1; b <= 1; b++) if (a || b) {
                int c = x + a, d = y + b; if (c < 0 || d < 0 || c >= NX || d >= NY) continue; int v = id(l, c, d);
                float len = (a && b) ? 1.414f : 1.f, best = 1e18; int bw = -1;
                for (int k = net.cls; k >= 0; k--) { int s = stat[k][v]; if (s != -1 && s != n) continue; float z = len * cost(k, v) * (k < net.cls ? 2.5f : 1.f); if (z < best) { best = z; bw = k; } }
                if (bw < 0) continue; float ng = g[u] + best;
                if (from[u] >= 0) { int pu = from[u]; int pr = pu % (NX * NY); if (pu / (NX * NY) == l && (x - pr % NX != a || y - pr / NX != b)) ng += 0.25f; }
                if (stamp[v] != st || ng < g[v] - 1e-4) { stamp[v] = st; g[v] = ng; from[v] = u; how[v] = bw; pq.push({ng + h(v), v}); }
            }
            int s = stat[2][id(0, x, y)];
            if (s == -1 || s == n) {
                float vc = (net.plane ? 5.f : 14.f) * cost(2, id(0, x, y));
                int v = id(1 - l, x, y); float ng = g[u] + vc;
                if (stamp[v] != st || ng < g[v] - 1e-4) { stamp[v] = st; g[v] = ng; from[v] = u; how[v] = 3; pq.push({ng + h(v), v}); }
            }
        }
        if (end < 0) { ok = false; if (net.plane) continue; else break; }
        Conn c; int e = end;
        for (int q = end; q != -1; q = from[q]) {
            int f = from[q]; if (f == -1) { c.s.push_back({q, (unsigned char)(c.s.empty() ? 0 : c.s.back().w == 2 ? 0 : c.s.back().w)}); }
            else if (how[q] == 3) c.s.push_back({q, 2}); else c.s.push_back({q, how[q]});
            tree.push_back(q);
        }
        // a via step stands for the hole and both layers
        for (auto& z : c.s) if (z.w == 2) tree.push_back((z.n + NX * NY) % (2 * NX * NY));
        out.push_back(c);
        if (!net.plane) { int i = tval[e]; int p = todo[i]; todo.erase(todo.begin() + i); for (int l = 0; l < (P[p].thru ? 2 : 1); l++) for (int q : padNodes(p, l)) tree.push_back(q); }
    }
    route_[n] = out; return ok;
}
// conflicts of a net against everyone else (own occupancy already removed)
int conflicts(int n, bool addHist) {
    int c = 0; for (auto& r : route_[n]) for (auto& s : r.s) { int k = s.w, q = k == 2 ? s.n % (NX * NY) : s.n; if (occ[k][q]) { c++; if (addHist) hist[k][q] += 0.6f; } } return c;
}
int main(int argc, char** v) {
    FILE* f = fopen(v[1], "r"); int np, nn, nk; int iters = atoi(v[3]); mt19937 rng(argc > 4 ? atoi(v[4]) : 1);
    if (fscanf(f, "%lf %lf %lf %lf %d %d %d", &X0, &Y0, &X1, &Y1, &np, &nn, &nk) != 7) return 1;
    NX = (int)round((X1 - X0) / GRID) + 1; NY = (int)round((Y1 - Y0) / GRID) + 1; S = 2 * NX * NY;
    N.resize(nn); route_.resize(nn); P.resize(np);
    for (auto& n : N) if (fscanf(f, "%d %d", &n.cls, &n.plane) != 2) return 1;
    for (int i = 0; i < np; i++) { auto& p = P[i]; if (fscanf(f, "%d %lf %lf %lf %lf %d %d %lf", &p.net, &p.x, &p.y, &p.w, &p.h, &p.round, &p.thru, &p.drill) != 8) return 1; if (p.net >= 0) N[p.net].pads.push_back(i); }
    struct K { double x, y, r; }; vector<K> ko(nk); for (auto& k : ko) if (fscanf(f, "%lf %lf %lf", &k.x, &k.y, &k.r) != 3) return 1;
    fclose(f);
    for (int k = 0; k < 3; k++) { stat[k].assign(S, -1); occ[k].assign(S, 0); hist[k].assign(S, 0); }
    double R[3] = {WID[0] / 2, WID[1] / 2, VIA_R};
    for (int a = 0; a < 3; a++) for (int b = 0; b < 3; b++) D[a][b] = mk(a == 2 && b == 2 ? max(2 * VIA_R + CLR, 2 * HOLE_R + H2H) : R[a] + R[b] + CLR);
    for (int y = 0; y < NY; y++) for (int x = 0; x < NX; x++) {
        double px = X0 + x * GRID, py = Y0 + y * GRID, e = min(min(px - X0, X1 - px), min(py - Y0, Y1 - py));
        for (int k = 0; k < 3; k++) { bool bad = e < 0.32 + R[k]; for (auto& z : ko) if (hypot(px - z.x, py - z.y) < z.r + R[k]) bad = true; if (bad) { block(k, id(0, x, y), -1); block(k, id(1, x, y), -1); } }
    }
    for (auto& p : P) {
        double m = max(p.w, p.h) / 2 + 1; int a = max(0, (int)((p.x - m - X0) / GRID)), b = min(NX - 1, (int)((p.x + m - X0) / GRID)), c = max(0, (int)((p.y - m - Y0) / GRID)), d = min(NY - 1, (int)((p.y + m - Y0) / GRID));
        for (int y = c; y <= d; y++) for (int x = a; x <= b; x++) {
            double px = X0 + x * GRID, py = Y0 + y * GRID, q = dist(p, px, py);
            for (int k = 0; k < 2; k++) if (q < R[k] + CLR) for (int l = 0; l < (p.thru ? 2 : 1); l++) block(k, id(l, x, y), p.net);
            if (q < VIA_R + 0.03) block(2, id(0, x, y), -1);                                 // never in or touching a pad
            else if (q < VIA_R + CLR) block(2, id(0, x, y), p.net);
            if (p.drill > 0 && hypot(px - p.x, py - p.y) < p.drill / 2 + HOLE_R + H2H) block(2, id(0, x, y), -1);
        }
    }
    g.resize(S); from.resize(S); how.resize(S); stamp.assign(S, 0); tstamp.assign(S, 0); tval.resize(S);
    vector<int> order; for (int n = 0; n < nn; n++) if (N[n].plane || N[n].pads.size() > 1) order.push_back(n);
    auto span = [&](int n) { double a = 1e9, b = -1e9, c = 1e9, d = -1e9; for (int p : N[n].pads) { a = min(a, P[p].x); b = max(b, P[p].x); c = min(c, P[p].y); d = max(d, P[p].y); } return N[n].plane ? 1e6 : b - a + d - c; };
    sort(order.begin(), order.end(), [&](int a, int b) { return span(a) < span(b); });
    vector<char> bad(nn, 1); int fails = 0, best = 1 << 30; vector<vector<Conn>> bestR; 
    for (int it = 0; it < iters; it++) {
        int nc = 0, nr = 0; fails = 0; if (it) shuffle(order.begin(), order.end(), rng);
        for (int n : order) {
            for (auto& r : route_[n]) mark(r, -1);
            if (bad[n] || conflicts(n, false)) { if (!routeNet(n)) { fails++; bad[n] = 1; } else bad[n] = 0; nr++; }
            for (auto& r : route_[n]) mark(r, 1);
        }
        for (int n : order) { for (auto& r : route_[n]) mark(r, -1); nc += conflicts(n, true); for (auto& r : route_[n]) mark(r, 1); }
        if (nc + 1000 * fails < best) { best = nc + 1000 * fails; bestR = route_; }
        if (it % 10 == 9 || nc + fails == 0) { printf("iter %d rerouted %d conflicts %d fails %d\n", it + 1, nr, nc, fails); fflush(stdout); }
        if (nc + fails == 0) { bestR = route_; break; }
        pres = min(pres * 1.25, 60.);
    }
    route_ = bestR;
    if (best == 0) {                       // shorten: reroute one net at a time around everything else, keep only strict improvements
        auto price = [&](int n) { double c = 0; for (auto& r : route_[n]) for (size_t i = 0; i + 1 < r.s.size(); i++) { if (r.s[i].w == 2) { c += N[n].plane ? 5 : 14; continue; }
            int a = r.s[i].n % (NX * NY), b = r.s[i + 1].n % (NX * NY); c += hypot(a % NX - b % NX, a / NX - b / NX) * (r.s[i].w < N[n].cls ? 2.5 : 1); } return c; };
        for (auto& h : hist) fill(h.begin(), h.end(), 0.f);
        for (auto& o : occ) fill(o.begin(), o.end(), 0);
        for (int n : order) for (auto& r : route_[n]) mark(r, 1);
        pres = 1e5;
        for (int it = 0; it < 6; it++) { int won = 0; shuffle(order.begin(), order.end(), rng);
            for (int n : order) { for (auto& r : route_[n]) mark(r, -1); auto old = route_[n]; double p0 = price(n);
                if (!routeNet(n) || conflicts(n, false) || price(n) > p0 - 1e-6) route_[n] = old; else won++;
                for (auto& r : route_[n]) mark(r, 1); }
            if (!won) break; }
    }
    f = fopen(v[2], "w"); double len = 0; int nv = 0;
    for (int n = 0; n < nn; n++) for (auto& c : route_[n]) {
        auto& s = c.s; auto L = [&](int q) { return q / (NX * NY); }; auto XX = [&](int q) { return X0 + (q % (NX * NY)) % NX * GRID; }; auto YY = [&](int q) { return Y0 + (q % (NX * NY)) / NX * GRID; };
        for (auto& z : s) if (z.w == 2) { fprintf(f, "V %d %.4f %.4f\n", n, XX(z.n), YY(z.n)); nv++; }
        // s runs from the end back to the source; the edge s[i]->s[i+1] was made by step i
        size_t i = 0; while (i + 1 < s.size()) {
            if (s[i].w == 2) { i++; continue; }
            int l = L(s[i].n), w = s[i].w; double ax = XX(s[i].n), ay = YY(s[i].n), dx = XX(s[i + 1].n) - ax, dy = YY(s[i + 1].n) - ay; size_t j = i + 1;
            while (j + 1 < s.size() && s[j].w == w && fabs(XX(s[j + 1].n) - XX(s[j].n) - dx) < 1e-6 && fabs(YY(s[j + 1].n) - YY(s[j].n) - dy) < 1e-6) j++;
            double bx = XX(s[j].n), by = YY(s[j].n); fprintf(f, "T %d %d %.2f %.4f %.4f %.4f %.4f\n", n, l, WID[w], ax, ay, bx, by); len += hypot(bx - ax, by - ay); i = j;
        }
    }
    fclose(f); printf("best conflicts %d (1000 per open net), %.0f mm of track, %d vias\n", best, len, nv);
}
