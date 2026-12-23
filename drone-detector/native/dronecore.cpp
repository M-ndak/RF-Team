// Signal core of the drone detector: burst finder, symbol-pattern matcher, channel scanner, weak-signal scan and
// DroneID sync search. Plain C interface, called from Python through ctypes (see dronedet/native.py).
#include <algorithm>
#include <atomic>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstring>
#include <functional>
#include <map>
#include <mutex>
#include <thread>
#include <vector>
#define POCKETFFT_NO_MULTITHREADING
#define POCKETFFT_CACHE_SIZE 64
#include "pocketfft_hdronly.h"

#ifdef _WIN32
#define API extern "C" __declspec(dllexport)
#else
#define API extern "C" __attribute__((visibility("default")))
#endif

typedef std::complex<float> cf;
typedef std::complex<double> cd;
typedef std::vector<cf> vcf;
static const double PI = 3.14159265358979323846;

static void fft(const cf *in, cf *out, size_t n, bool fwd) {
    pocketfft::shape_t s{n};
    pocketfft::stride_t st{(ptrdiff_t)sizeof(cf)};
    pocketfft::c2c(s, st, st, {0}, fwd, in, out, fwd ? 1.f : 1.f / n, 1);
}
static size_t good(size_t n) { return pocketfft::detail::util::good_size_cmplx(n); }

static void parallel(int nthreads, int n, const std::function<void(int)> &f) {
    if (nthreads <= 1 || n <= 1) {
        for (int i = 0; i < n; i++) f(i);
        return;
    }
    std::atomic<int> k(0);
    std::vector<std::thread> t;
    auto w = [&] { for (int i; (i = k++) < n;) f(i); };
    for (int i = 1; i < std::min(nthreads, n); i++) t.emplace_back(w);
    w();
    for (auto &q : t) q.join();
}

static double percentile(std::vector<float> &v, double p) {           // linear interpolation, like numpy
    if (v.empty()) return 0;
    double x = p / 100 * (v.size() - 1);
    size_t i = (size_t)x;
    std::nth_element(v.begin(), v.begin() + i, v.end());
    double a = v[i];
    if (i + 1 >= v.size() || x == i) return a;
    double b = *std::min_element(v.begin() + i + 1, v.end());
    return a + (b - a) * (x - i);
}

// running mean of width w, centred like scipy.ndimage.uniform_filter1d (nearest edges)
static void smooth(const std::vector<float> &a, std::vector<float> &o, int w) {
    int n = (int)a.size(), l = w / 2;
    o.resize(n);
    if (w <= 1) { o = a; return; }
    double s = 0;
    auto at = [&](int i) { return (double)a[std::min(std::max(i, 0), n - 1)]; };
    for (int i = -l; i < -l + w; i++) s += at(i);
    for (int i = 0; i < n; i++) {
        o[i] = (float)(s / w);
        s += at(i - l + w) - at(i - l);
    }
}

// ------------------------------------------------------------------ channel extraction
struct Spec {                 // transform of a stretch of signal, from which channels are cut
    vcf X;
    size_t n = 0;             // original length
    double fs = 0;
    void make(const cf *x, size_t len, double rate, size_t size) {
        n = len; fs = rate;
        X.assign(size, cf(0));
        std::copy(x, x + len, X.begin());
        vcf Y(size);
        fft(X.data(), Y.data(), size, true);
        X.swap(Y);
    }
    // shift f to 0, keep bw, resample to r (exact rate fs*m/size)
    void cut(double f, double bw, double r, vcf &y) const {
        long G = (long)X.size(), m = std::lround(G * r / fs), k = std::lround(f * G / fs);
        long h = std::max(2L, std::min({(long)(bw / 2 * G / fs), m / 2 - 1, G / 2 - 1}));
        static thread_local vcf Y;                                   // kept between calls: fresh memory is slow
        Y.assign(m, cf(0));
        long lim = G / 2 - 1;
        for (long i = -h; i <= h; i++) {
            long q = i + k;
            if (q < -lim || q > lim) continue;                       // beyond the recording's own band
            Y[i < 0 ? i + m : i] = X[q < 0 ? q + G : q];
        }
        y.resize(m);
        fft(Y.data(), y.data(), m, false);
        float g = (float)m / G;
        size_t keep = std::min((size_t)(n * r / fs), (size_t)m);
        y.resize(keep);
        double d = f - k * fs / G;
        if (std::abs(d) * keep / r < 0.01) {
            for (auto &v : y) v *= g;
        } else {
            cd p(g), st = std::polar(1.0, -2 * PI * d / r);
            for (size_t i = 0; i < keep; i++) { y[i] *= cf(p); p *= st; }
        }
    }
};

static size_t smooth_size(size_t n, double fs, const std::vector<double> &rates) {
    // a length where every wanted output rate gives a whole, fast transform length
    static std::mutex mu;
    static std::map<std::pair<size_t, double>, size_t> memo;
    std::lock_guard<std::mutex> l(mu);
    auto key = std::make_pair(n, fs);
    auto it = memo.find(key);
    if (it != memo.end()) return it->second;
    size_t best = good(n);
    for (size_t g = good(n); g < n * 1.12 + 5000; g = good(g + 1)) {
        bool ok = true;
        for (double r : rates) {
            double m = g * r / fs;
            if (std::abs(m - std::round(m)) > 1e-4 || good((size_t)std::lround(m)) != (size_t)std::lround(m)) { ok = false; break; }
        }
        if (ok) { best = g; break; }
    }
    if (memo.size() > 64) memo.clear();
    return memo[key] = best;
}

// ------------------------------------------------------------------ symbol pattern test
struct Match { double rho = 0, ctrl = 0, ev = 0; int sym = 0; };

static double fold(const cf *y, int n, int L, int T, int w, int *sym, bool relative = true) {
    int N = n - L;
    if (N - w + 1 < 1) return 0;
    std::vector<cd> A(T, cd(0));
    std::vector<double> B(T, 0);
    std::vector<int> C(T, 0);
    cd a(0);
    double b = 0;
    auto p = [&](int i) { return cd(y[i + L]) * std::conj(cd(y[i])); };
    auto e = [&](int i) { return 0.5 * ((double)std::norm(y[i + L]) + (double)std::norm(y[i])); };
    for (int i = 0; i < w; i++) { a += p(i); b += e(i); }
    for (int i = 0;; i++) {
        int t = i % T;
        A[t] += a; B[t] += b; C[t]++;
        if (i + w >= N) break;
        a += p(i + w) - p(i);
        b += e(i + w) - e(i);
    }
    double tot = 0;
    for (double v : B) tot += v;
    double best = 0;
    int o = 0;
    for (int t = 0; t < T; t++) {
        double r = std::abs(A[t]) / (B[t] + 1e-3 * tot / T + 1e-20);
        if (r > best) { best = r; o = t; }
    }
    if (sym) *sym = C[o];
    return best;
}

static Match cp_test(const cf *y, int n, double fs, double bw, double scs, double ratio) {
    Match m;
    int L = (int)std::lround(fs / scs), cp = std::max(3, (int)std::lround(L * ratio)), w = std::max(3, (int)std::lround(cp * 0.9));
    if (n < L + cp + w + 4) return m;
    m.rho = fold(y, n, L, L + cp, w, &m.sym);
    if (m.rho > 0.25)
        for (double f : {0.83, 0.91, 1.09, 1.17}) {
            int l = (int)(L * f);
            if (l + cp + w + 4 < n) m.ctrl = std::max(m.ctrl, fold(y, n, l, l + cp, w, nullptr));
        }
    double dof = std::max(1.5, m.sym * w / fs * bw), trials = (L + cp) / std::max(1.0, fs / bw), r = std::min(m.rho, .99999);
    m.ev = std::max(0.0, -(dof - 1) * std::log10(std::max(1e-12, 1 - r * r)) - std::log10(std::max(trials, 1.0)));
    return m;
}

static double rate_for(double bw, double base) {
    double r = base * 8;
    while (r / 2 >= 1.25 * bw && r / 2 >= base / 8) r /= 2;
    return r;
}

// ------------------------------------------------------------------ interface structures (all doubles, so Python can mirror them easily)
struct Pattern { double scs, ratio, base, bw_min, bw_max; };
struct Scan { double pattern, bw, rate, step, symbols; };             // pattern: index into the pattern list
struct Config {
    double fs, fc, half, nfft, snr_db, dyn_db, min_burst_us, max_burst_us, min_bw, dc_notch, max_bursts;
    double rho_min, margin, ev_min, min_symbols;
    double scan_on, scan_ev, scan_rho, scan_margin;
    double deep_on, deep_z, deep_step;
    double did_on, did_min;
    double skip_s;                                                     // start of the block already handled before
    double threads;
};
struct Burst { double t, dur, f, bw, snr, fill, us, cv, papr, kurt, flat, fdev, rho, ctrl, ev, fp, a, b; };
struct Hit { double kind, t, dur, f, bw, rho, ctrl, ev, fp; };        // kind 1 scan, 2 weak video, 3 DroneID sync

// ------------------------------------------------------------------ spectrogram
struct Gram {
    int nt = 0, nf = 0, F = 0, lo = 0;                                 // F kept bins, first kept bin (fftshifted)
    std::vector<float> S;
    std::vector<double> f;
    void axis(double fs, int nfft, double half) {
        nf = nfft; f.clear(); lo = -1;
        for (int i = 0; i < nf; i++) {
            double q = (i - nf / 2) * fs / nf;
            if (std::abs(q) <= half) { if (lo < 0) lo = i; f.push_back(q); }
        }
        F = (int)f.size();
    }
    void rows(const cf *x, const std::vector<int> &r, int threads) {
        nt = (int)r.size();
        S.resize((size_t)nt * F);
        std::vector<float> w(nf);
        for (int i = 0; i < nf; i++) w[i] = (float)(0.5 - 0.5 * std::cos(2 * PI * i / (nf - 1)));
        int chunk = 64;
        parallel(threads, (nt + chunk - 1) / chunk, [&](int c) {
            vcf a(nf), b(nf);
            for (int k = c * chunk; k < std::min(nt, (c + 1) * chunk); k++) {
                const cf *q = x + (size_t)r[k] * nf;
                for (int i = 0; i < nf; i++) a[i] = q[i] * w[i];
                fft(a.data(), b.data(), nf, true);
                float *o = &S[(size_t)k * F];
                for (int i = 0; i < F; i++) o[i] = std::norm(b[(i + lo - nf / 2 + nf) % nf]);
            }
        });
    }
};

API int dc_version() { return 2; }

// noise floor per kept frequency bin. Returns the number of bins.
API int dc_floor(const float *iq, int64_t n, double fs, double half, int nfft, double pct, double gain, float *out, int max_out) {
    const cf *x = (const cf *)iq;
    int nt = (int)(n / nfft), step = std::max(3, nt / 260);
    std::vector<int> r;
    for (int k = 0; k < nt - 3; k += step) for (int j = 0; j < 3; j++) r.push_back(k + j);
    Gram g;
    g.axis(fs, nfft, half);
    if (r.empty() || g.F > max_out) return 0;
    g.rows(x, r, 1);
    int K = (int)r.size() / 3, F = g.F;
    std::vector<float> m((size_t)K * F), fl(F), v(K);
    for (int k = 0; k < K; k++)
        for (int i = 0; i < F; i++) m[(size_t)k * F + i] = (g.S[(size_t)(3 * k) * F + i] + g.S[(size_t)(3 * k + 1) * F + i] + g.S[(size_t)(3 * k + 2) * F + i]) / 3;
    for (int i = 0; i < F; i++) {
        int a = std::max(0, i - 1), b = std::min(F - 1, i + 1);
        for (int k = 0; k < K; k++) { const float *q = &m[(size_t)k * F]; v[k] = (q[a] + q[i] + q[b]) / 3; }
        fl[i] = (float)(percentile(v, pct) * gain);
    }
    std::vector<float> q;
    for (int i = 0; i < F; i++) {                                      // median of 9 bins
        q.clear();
        for (int j = i - 4; j <= i + 4; j++) q.push_back(fl[std::min(std::max(j, 0), F - 1)]);
        std::nth_element(q.begin(), q.begin() + 4, q.end());
        out[i] = q[4] + 1e-20f;
    }
    return F;
}

static void find_bursts(const Gram &g, const Config &c, const float *fl, std::vector<Burst> &out) {
    int nt = g.nt, F = g.F;
    std::vector<float> S(g.S.size()), top(nt), tm(nt);
    std::vector<uint8_t> mask(g.S.size());
    std::vector<float> h((size_t)nt * F);
    for (int k = 0; k < nt; k++) {
        const float *s = &g.S[(size_t)k * F];
        float *o = &h[(size_t)k * F];
        for (int i = 0; i < F; i++) o[i] = (s[std::max(i - 1, 0)] + s[i] + s[std::min(i + 1, F - 1)]) / 3;
    }
    for (int k = 0; k < nt; k++) {
        const float *a = &h[(size_t)std::max(k - 1, 0) * F], *b = &h[(size_t)k * F], *d = &h[(size_t)std::min(k + 1, nt - 1) * F];
        float *o = &S[(size_t)k * F], t = 0;
        for (int i = 0; i < F; i++) { o[i] = (a[i] + b[i] + d[i]) / 3; t = std::max(t, o[i]); }
        top[k] = t;
    }
    for (int k = 0; k < nt; k++) tm[k] = std::max({top[std::max(k - 1, 0)], top[k], top[std::min(k + 1, nt - 1)]});
    float thr = (float)std::pow(10, c.snr_db / 10), dyn = (float)std::pow(10, -c.dyn_db / 10);
    int c0 = -1, c1 = -1;
    if (c.dc_notch > 0) for (int i = 0; i < F; i++) if (std::abs(g.f[i]) < c.dc_notch) { if (c0 < 0) c0 = i; c1 = i; }
    for (int k = 0; k < nt; k++) {
        const float *s = &S[(size_t)k * F];
        uint8_t *m = &mask[(size_t)k * F];
        float d = tm[k] * dyn;
        for (int i = 0; i < F; i++) m[i] = s[i] > thr * fl[i] && s[i] > d;
        if (c0 > 0 && c1 + 1 < F) { uint8_t v = m[c0 - 1] & m[c1 + 1]; for (int i = c0; i <= c1; i++) m[i] = v; }
        else if (c0 >= 0) for (int i = c0; i <= c1; i++) m[i] = 0;
    }
    // closing with a 2 x 7 element: joins gaps of up to 6 bins and 1 row
    std::vector<uint8_t> m1(mask.size()), m2(mask.size());
    for (int k = 0; k < nt; k++) {
        const uint8_t *a = &mask[(size_t)k * F], *b = k > 0 ? a - F : a;
        uint8_t *o = &m1[(size_t)k * F];
        for (int i = 0; i < F; i++) if (a[i] | (k > 0 ? b[i] : 0)) for (int j = std::max(0, i - 3); j <= std::min(F - 1, i + 3); j++) o[j] = 1;
    }
    for (int k = 0; k < nt; k++) {
        const uint8_t *a = &m1[(size_t)k * F], *b = k + 1 < nt ? a + F : a;
        uint8_t *o = &m2[(size_t)k * F];
        int run = 0;
        for (int i = -3; i < F + 3; i++) {
            int j = std::min(std::max(i, 0), F - 1);
            run = (a[j] & b[j]) ? run + 1 : 0;
            if (run >= 7 && i - 3 >= 0) o[i - 3] = 1;
        }
    }
    // connected areas (4 neighbours), union-find on runs
    struct Run { int k, a, b, p; };
    std::vector<Run> R;
    std::vector<int> par;
    std::function<int(int)> root = [&](int i) { while (par[i] != i) i = par[i] = par[par[i]]; return i; };
    size_t prev0 = 0, prev1 = 0;
    for (int k = 0; k < nt; k++) {
        const uint8_t *m = &m2[(size_t)k * F];
        size_t s0 = R.size();
        for (int i = 0; i < F;) {
            if (!m[i]) { i++; continue; }
            int a = i;
            while (i < F && m[i]) i++;
            R.push_back({k, a, i, 0});
            par.push_back((int)par.size());
        }
        size_t q = prev0;
        for (size_t r = s0; r < R.size(); r++) {
            while (q < prev1 && R[q].b <= R[r].a) q++;
            for (size_t z = q; z < prev1 && R[z].a < R[r].b; z++) par[root((int)r)] = root((int)z);
        }
        prev0 = s0; prev1 = R.size();
    }
    struct Box { int a = 1 << 30, b = -1, l = 1 << 30, h = -1; double sn = 0; long n = 0; };
    std::map<int, Box> box;
    for (size_t r = 0; r < R.size(); r++) {
        Box &q = box[root((int)r)];
        q.a = std::min(q.a, R[r].k); q.b = std::max(q.b, R[r].k + 1); q.l = std::min(q.l, R[r].a); q.h = std::max(q.h, R[r].b);
        const float *s = &S[(size_t)R[r].k * F];
        for (int i = R[r].a; i < R[r].b; i++) if (!(c0 >= 0 && i >= c0 && i <= c1)) q.sn += s[i] / fl[i];
        q.n += R[r].b - R[r].a;
    }
    double dt = g.nf / c.fs, df = c.fs / g.nf;
    std::vector<float> ps, p2, tmp;
    for (auto &kv : box) {
        Box &q = kv.second;
        if ((q.b - q.a) * dt < c.min_burst_us * 1e-6 || (q.h - q.l) * df < c.min_bw * 0.7) continue;
        int lo = std::max(0, q.l - 1), hi = std::min(F, q.h + 1);
        ps.assign(hi - lo, 0);
        for (int k = q.a; k < q.b; k++) { const float *s = &g.S[(size_t)k * F]; for (int i = lo; i < hi; i++) ps[i - lo] += s[i]; }
        smooth(ps, p2, 5);
        tmp = p2;
        double cut = percentile(tmp, 90) / 10;
        int l = -1, h = -1;
        for (int i = 0; i < hi - lo; i++) if (p2[i] > cut) { if (l < 0) l = i; h = i; }
        if (l < 0) continue;
        l += lo; h += lo;
        double bw = (h - l + 1) * df;
        if (bw < c.min_bw) continue;
        Burst b;
        std::memset(&b, 0, sizeof b);
        b.a = q.a; b.b = q.b; b.t = q.a * dt; b.dur = (q.b - q.a) * dt; b.f = (g.f[l] + g.f[h]) / 2; b.bw = bw; b.fp = -1;
        b.snr = 10 * std::log10(std::max(q.sn / q.n, 1e-9)); b.fill = (double)q.n / ((q.b - q.a) * (double)(q.h - q.l));
        out.push_back(b);
    }
    if (out.size() > c.max_bursts) {
        std::sort(out.begin(), out.end(), [](const Burst &a, const Burst &b) { return a.snr > b.snr; });
        out.resize((size_t)c.max_bursts);
    }
    std::sort(out.begin(), out.end(), [](const Burst &a, const Burst &b) { return a.t < b.t; });
}

static void analyse(const cf *x, int64_t n, const Config &c, const std::vector<Pattern> &P, Burst &b) {
    double fs = c.fs;
    int64_t g = (int64_t)(40e-6 * fs), i0 = std::max<int64_t>(0, (int64_t)(b.t * fs) - g), i1 = std::min<int64_t>(n, (int64_t)((b.t + b.dur) * fs) + g);
    int64_t len = std::min<int64_t>(i1 - i0, (int64_t)(c.max_burst_us * 1e-6 * fs));
    if (len < 40) return;
    Spec sp;
    sp.make(x + i0, len, fs, good(len));
    double r = rate_for(b.bw, 15.36e6);
    vcf y;
    sp.cut(b.f, std::min(b.bw * 1.12 + 60e3, r * .98), r, y);
    std::vector<float> e(y.size()), s;
    for (size_t i = 0; i < y.size(); i++) e[i] = std::norm(y[i]);
    smooth(e, s, std::max(3, (int)(6e-6 * r)));
    std::vector<float> q = s;
    float thr = (float)(percentile(q, 80) * 0.25);
    int u = 0, v = (int)y.size();
    while (u < v && s[u] <= thr) u++;
    while (v > u && s[v - 1] <= thr) v--;
    if (v - u < 20) return;
    // waveform features
    int N = v - u;
    const cf *z = y.data() + u;
    double mean = 0, p2 = 0;
    for (int i = 0; i < N; i++) { double w = e[u + i]; mean += w; p2 += w * w; }
    mean = mean / N + 1e-20;
    q.assign(e.begin() + u, e.begin() + v);
    b.papr = 10 * std::log10(percentile(q, 99.9) / mean);
    b.kurt = p2 / N / mean / mean;
    {
        int m = std::min(N, 1 << 15);
        vcf a(m), o(m);
        for (int i = 0; i < m; i++) a[i] = z[i] * (float)(0.5 - 0.5 * std::cos(2 * PI * i / (m - 1)));
        size_t G = good(m);
        a.resize(G); o.resize(G);
        fft(a.data(), o.data(), G, true);
        std::vector<float> w(G), w2;
        for (size_t i = 0; i < G; i++) w[i] = std::norm(o[(i + G / 2) % G]);
        smooth(w, w2, std::max(1, (int)G / 256));
        double lg = 0, sm = 0;
        long cnt = 0;
        for (size_t i = 0; i < G; i++) if (std::abs(((double)i - (double)(G / 2)) * r / G) <= b.bw * 0.45) { lg += std::log(w2[i] + 1e-20); sm += w2[i] + 1e-20; cnt++; }
        if (cnt) b.flat = std::exp(lg / cnt) / (sm / cnt);
        std::vector<float> d(N - 1);
        for (int i = 0; i + 1 < N; i++) d[i] = (float)(std::arg(z[i + 1] * std::conj(z[i])) * r / 2 / PI);
        q = d;
        float md = (float)percentile(q, 50);
        for (auto &k : d) k = std::abs(k - md);
        b.fdev = percentile(d, 50) / 1e3;
        // envelope variation, away from the edges
        int k = (int)(8e-6 * r), a0 = N > 4 * k ? k : 0, a1 = N - a0;
        double s1 = 0, s2 = 0;
        for (int i = a0; i < a1; i++) {
            cf t = (z[std::max(i - 1, 0)] + z[i] + z[std::min(i + 1, N - 1)]) / 3.f;
            double w3 = std::abs(t);
            s1 += w3; s2 += w3 * w3;
        }
        s1 /= a1 - a0; s2 /= a1 - a0;
        b.cv = std::sqrt(std::max(0.0, s2 - s1 * s1)) / (s1 + 1e-12);
    }
    b.us = len == i1 - i0 ? N / r * 1e6 : b.dur * 1e6;
    double bev = -1;
    vcf y2;
    for (size_t k = 0; k < P.size(); k++) {
        if (b.bw < P[k].bw_min || b.bw > P[k].bw_max || b.us < c.min_symbols * 1e6 / P[k].scs * (1 + P[k].ratio) - 8) continue;
        double w = rate_for(b.bw, P[k].base);
        const cf *d = z;
        int m = N;
        if (w != r) {
            sp.cut(b.f, std::min(b.bw * 1.12 + 60e3, w * .98), w, y2);
            int a0 = (int)(u * w / r), a1 = std::min((int)(v * w / r), (int)y2.size());
            d = y2.data() + a0;
            m = a1 - a0;
        }
        Match t = cp_test(d, m, w, b.bw, P[k].scs, P[k].ratio);
        if (bev < 0 && t.rho > b.rho) { b.rho = t.rho; b.ctrl = t.ctrl; }
        if (t.rho >= c.rho_min && t.rho - t.ctrl >= c.margin && (t.ctrl <= 0.65 * t.rho || (t.rho >= 0.9 && t.rho - t.ctrl >= 0.2)) && t.ev >= c.ev_min && t.ev > bev) {
            bev = t.ev; b.rho = t.rho; b.ctrl = t.ctrl; b.ev = t.ev; b.fp = (double)k;
        }
    }
}

// Slides the pattern test along one channel: no visible burst needed.
static void scan_channel(const Spec &sp, const Config &c, const Pattern &P, const Scan &sc, double f, std::vector<Hit> &out) {
    static thread_local vcf y;
    static thread_local std::vector<float> buf;
    sp.cut(f, sc.bw, sc.rate, y);
    int n = (int)y.size(), L = (int)std::lround(sc.rate / P.scs), cp = std::max(3, (int)std::lround(L * P.ratio)), w = std::max(3, (int)std::lround(cp * .9));
    int T = L + cp, K = (int)sc.symbols, span = K * T + L, N = n - L;
    if (n < span + w) return;
    // lag product and power, summed over one guard interval, then over K symbols (plain float arrays so the compiler can vectorise)
    int M = N - w + 1, R = M - (K - 1) * T;
    if (R < 1) return;
    if (buf.size() < (size_t)N * 3 + (size_t)M * 3 + (size_t)R) buf.resize((size_t)N * 3 + (size_t)M * 3 + (size_t)R);
    float *__restrict pr = buf.data(), *__restrict pi = pr + N, *__restrict pe = pi + N, *__restrict ar = pe + N, *__restrict ai = ar + M, *__restrict ae = ai + M,
          *__restrict rho = ae + M;
    {
        const float *u = (const float *)y.data(), *v = (const float *)(y.data() + L);
        for (int i = 0; i < N; i++) {
            float a = u[2 * i], b = u[2 * i + 1], p = v[2 * i], q = v[2 * i + 1];
            pr[i] = p * a + q * b; pi[i] = q * a - p * b; pe[i] = 0.5f * (a * a + b * b + p * p + q * q);
        }
    }
    double sr = 0, si = 0, se = 0, tot = 0;
    for (int i = 0; i < w - 1; i++) { sr += pr[i]; si += pi[i]; se += pe[i]; }
    for (int i = 0; i < M; i++) {
        sr += pr[i + w - 1]; si += pi[i + w - 1]; se += pe[i + w - 1];
        ar[i] = (float)sr; ai[i] = (float)si; ae[i] = (float)se; tot += se;
        sr -= pr[i]; si -= pi[i]; se -= pe[i];
    }
    float reg = (float)(1e-3 * tot / M * K) + 1e-20f;
    for (int c0 = 0; c0 < R; c0 += 1024) {                             // small chunks stay in cache
        alignas(32) float qr[1024] = {0}, qi[1024] = {0}, qe[1024] = {0};
        int m = std::min(R - c0, 1024);
        for (int k = 0; k < K; k++) {
            const float *__restrict a = ar + c0 + k * T, *__restrict b = ai + c0 + k * T, *__restrict d = ae + c0 + k * T;
            for (int i = 0; i < m; i++) { qr[i] += a[i]; qi[i] += b[i]; qe[i] += d[i]; }
        }
        for (int i = 0; i < m; i++) rho[c0 + i] = std::sqrt(qr[i] * qr[i] + qi[i] * qi[i]) / (qe[i] + reg);
    }
    double dof = std::max(1.5, K * w / sc.rate * std::min(P.bw_max, sc.bw)), trials = std::log10(std::max(1.0, n / (sc.rate / sc.bw)));
    double need = std::max(c.scan_rho, std::sqrt(std::max(0.0, 1 - std::pow(10, -(c.scan_ev + trials) / (dof - 1)))));
    int step = K * T / 2;
    int64_t last = -1000000;
    for (int i = 0; i < R; i += step) {
        int j = (int)(std::max_element(rho + i, rho + std::min(R, i + step)) - rho);
        if (rho[j] < need || j - last < step) continue;
        // How many independent samples does this match really rest on? Narrow or patchy signals (Bluetooth, tones) hold far fewer than white noise does.
        double p1 = 0, p2 = 0;
        for (int k = 0; k < K; k++) { double v = ae[j + k * T]; p1 += v; p2 += v * v; }
        double keff = p1 * p1 / (p2 + 1e-30), r0 = 0, wide = 1;
        for (int k = 0; k < K; k++) for (int q = 0; q < w; q++) r0 += std::norm(y[j + k * T + q]);
        for (int l = 1; l < std::min(w, 24); l++) {
            cd v(0);
            for (int k = 0; k < K; k++) for (int q = 0; q + l < w; q++) v += cd(y[j + k * T + q + l] * std::conj(y[j + k * T + q]));
            wide += 2 * std::norm(v) / (r0 * r0 + 1e-30);
        }
        double de = std::max(1.5, std::min(dof, keff * w / wide));
        double r = std::min((double)rho[j], .99999), ev = -(de - 1) * std::log10(1 - r * r) - trials;
        if (ev < c.scan_ev) continue;
        // the same stretch at deliberately wrong timings, and away from the guard interval at the right one
        int a0 = std::max(0, j - 2), len = std::min(n - a0, span + w + 4);
        double ctrl = 0;
        for (int o = T / 4; o <= 3 * T / 4; o += std::max(1, w / 2)) if (j + o < R) ctrl = std::max(ctrl, (double)rho[j + o] * 0.8);
        for (double q : {0.83, 0.91, 1.09, 1.17}) { int l = (int)(L * q); if (rho[j] - ctrl >= c.scan_margin && l + cp + w + 4 < len) ctrl = std::max(ctrl, fold(y.data() + a0, len, l, l + cp, w, nullptr)); }
        if (rho[j] - ctrl < c.scan_margin) continue;
        if (K == 1) {                                                  // repeated-block pattern: the link is narrow, so a slice of wide Wi-Fi must not pass
            static thread_local vcf z;
            double in = 0, side[2] = {1e30, 1e30};
            bool v_bad = false;
            auto power = [&](double at, double bw) {
                sp.cut(f + at, bw, sc.rate, z);
                double q = 0;
                for (int i = 0; i < w; i++) q += std::norm(z[j + i]) + std::norm(z[j + i + L]);
                return q / bw;
            };
            if (de < 0.45 * dof) continue;                             // the link fills its channel evenly; tones and slivers do not
            in = power(0, sc.bw);
            if (f - 2.4e6 >= -c.fs / 2 * .97) side[0] = power(-1.85e6, 1.1e6);
            if (f + 2.4e6 <= c.fs / 2 * .97) side[1] = power(1.85e6, 1.1e6);
            for (double v : side) if (v < 1e29 && v > in) v_bad = true; // the skirt of something stronger next door
            if (v_bad) continue;
            if (std::min(side[0], side[1]) > in * std::min(0.8, 0.1 + 1.4 * (1 - rho[j]))) continue;
        }
        out.push_back({1, j / sc.rate, K * T / sc.rate, f, sc.bw, rho[j], ctrl, ev, sc.pattern});
        last = j;
    }
}

static void deep_channel(const Spec &sp, const Config &c, double f, std::vector<Hit> &out) {
    const double r = 7.68e6;
    vcf y;
    sp.cut(f, 5.6e6, r, y);
    const int W = 153600, S = 3840;                                    // 20 ms windows, 0.5 ms slots
    for (size_t s0 = (size_t)(c.skip_s * r); s0 + W <= y.size() + 64; s0 += W) {
        int n = (int)std::min((size_t)W, y.size() - s0);
        std::vector<float> e(n), m;
        for (int i = 0; i < n; i++) e[i] = std::norm(y[s0 + i]);
        smooth(e, m, 76);
        vcf z(n);
        for (int i = 0; i < n; i++) z[i] = y[s0 + i] / std::sqrt(std::max(m[i], 1e-20f));
        double R[3];
        int lags[3] = {512, 470, 563};
        for (int q = 0; q < 3; q++) {
            int L = lags[q], k = (n - L) / S;
            if (k < 6) return;
            std::vector<cd> g(S, cd(0)), h(S);
            for (int i = 0; i < k * S; i++) g[i % S] += cd(z[i + L] * std::conj(z[i]));
            cd a(0);
            for (int i = 0; i < 36; i++) a += g[i];
            for (int i = 0; i < S; i++) { h[i] = a; a += g[(i + 36) % S] - g[i]; }
            std::vector<float> v(552);
            for (int o = 0; o < 552; o++) { cd t(0); for (int j = 0; j < 7; j++) t += h[(o + (int)std::lround(j * S / 7.0)) % S]; v[o] = (float)std::abs(t); }
            float mx = *std::max_element(v.begin(), v.end());
            R[q] = mx / (percentile(v, 50) + 1e-12);
        }
        double ctrl = std::max(R[1], R[2]);
        if (R[0] >= c.deep_z && R[0] - ctrl >= 1.5) out.push_back({2, s0 / r, .02, f, 9e6, R[0], ctrl, std::pow(R[0] * .8326, 2) / std::log(10.), 0});
    }
}

static void zc_half(int root, vcf &t) {                                // DroneID sync symbol at 7.68 MS/s, inner 460 carriers
    vcf X(512, cf(0));
    for (int k = -230; k <= 230; k++) if (k) { double n = k + 300; X[(k + 512) % 512] = cf(std::polar(1.0, -PI * root * n * (n + 1) / 601)); }
    t.resize(512);
    fft(X.data(), t.data(), 512, false);
    double e = 0;
    for (auto &v : t) e += std::norm(v);
    for (auto &v : t) v /= (float)std::sqrt(e);
}

static void droneid_channel(const Spec &sp, const Config &c, double f, std::vector<Hit> &out) {
    const double r = 7.68e6;
    vcf y;
    sp.cut(f, 6.9e6, r, y);
    size_t n = y.size();
    if (n < 5000) return;
    size_t m = good(n + 512), E = n - 511;
    vcf a(m, cf(0)), F(m), z(m), Z(m), o(m);
    std::copy(y.begin(), y.end(), a.begin());
    fft(a.data(), F.data(), m, true);
    std::vector<float> cor[2];
    std::vector<double> e(n + 1, 0);
    for (size_t i = 0; i < n; i++) e[i + 1] = e[i] + std::norm(y[i]);
    for (int q = 0; q < 2; q++) {
        vcf t;
        zc_half(q ? 147 : 600, t);
        std::fill(z.begin(), z.end(), cf(0));
        std::copy(t.begin(), t.end(), z.begin());
        fft(z.data(), Z.data(), m, true);
        for (size_t i = 0; i < m; i++) Z[i] = F[i] * std::conj(Z[i]);
        fft(Z.data(), o.data(), m, false);
        cor[q].resize(E);
        for (size_t i = 0; i < E; i++) cor[q][i] = std::abs(o[i]) / (float)std::sqrt(std::max(e[i + 512] - e[i], 1e-20 + e[n] / n * 512 * 1e-3));
    }
    const size_t d = 2 * (512 + 36);
    std::vector<float> j(E - d);
    for (size_t i = 0; i < E - d; i++) {
        float mx = 0;
        for (size_t k = i + d - 4; k <= std::min(E - 1, i + d + 4); k++) mx = std::max(mx, cor[1][k]);
        j[i] = std::min(cor[0][i], mx);
    }
    for (int k = 0; k < 8; k++) {
        size_t i = std::max_element(j.begin(), j.end()) - j.begin();
        if (j[i] < c.did_min) break;
        out.push_back({3, i / r - 3 * 71.4e-6, 6.4e-4, f, 9e6, j[i], 0, 0, 0});
        std::fill(j.begin() + (i > 6000 ? i - 6000 : 0), j.begin() + std::min(j.size(), i + 6000), 0.f);
    }
}

// Runs everything on one block. image: cols*rows dB values (may be null). Returns 0 when fine.
API int dc_process(const float *iq, int64_t n, const Config *cfg, const Pattern *pat, int npat, const Scan *scans, int nscan, const double *did, int ndid,
                   const float *floor_, Burst *bursts, int max_bursts, int *nbursts, Hit *hits, int max_hits, int *nhits, float *image, int cols, int rows) {
    try {
        const cf *x = (const cf *)iq;
        const Config &c = *cfg;
        std::vector<Pattern> P(pat, pat + npat);
        int th = std::max(1, (int)c.threads);
        *nbursts = *nhits = 0;
        Gram g;
        g.axis(c.fs, (int)c.nfft, c.half);
        int nt = (int)(n / g.nf);
        if (nt < 8) return 0;
        std::vector<int> r(nt);
        for (int i = 0; i < nt; i++) r[i] = i;
        g.rows(x, r, th);
        std::vector<Burst> B;
        find_bursts(g, c, floor_, B);
        parallel(th, (int)B.size(), [&](int i) { analyse(x, n, c, P, B[i]); });
        for (auto &b : B) { if (*nbursts >= max_bursts) break; bursts[(*nbursts)++] = b; }

        struct Job { int kind, s; double f; };
        std::vector<Job> J;
        std::vector<double> rates;
        if (c.scan_on) for (int s = 0; s < nscan; s++) {
            rates.push_back(scans[s].rate);
            double lim = c.half - std::min(scans[s].bw * 0.35, 3e6);
            for (double f = -std::floor(lim / scans[s].step) * scans[s].step; f <= lim + 1; f += scans[s].step) J.push_back({1, s, f});
        }
        if (c.deep_on) {
            double lim = c.half - 3e6;
            if (lim > 0) for (double f = -std::floor(lim / c.deep_step) * c.deep_step; f <= lim + 1; f += c.deep_step) J.push_back({2, 0, f});
        }
        if (c.did_on) for (int i = 0; i < ndid; i++) if (std::abs(did[i] - c.fc) + 4.6e6 <= c.half) J.push_back({3, 0, did[i] - c.fc});
        if (!J.empty()) {
            rates.push_back(7.68e6);
            Spec sp;
            sp.make(x, n, c.fs, smooth_size(n, c.fs, rates));
            std::vector<std::vector<Hit>> H(J.size());
            parallel(th, (int)J.size(), [&](int i) {
                if (J[i].kind == 1) scan_channel(sp, c, P[(int)scans[J[i].s].pattern], scans[J[i].s], J[i].f, H[i]);
                else if (J[i].kind == 2) deep_channel(sp, c, J[i].f, H[i]);
                else droneid_channel(sp, c, J[i].f, H[i]);
            });
            for (auto &h : H) for (auto &q : h) if (*nhits < max_hits) hits[(*nhits)++] = q;
        }
        if (image) {
            int skip = (int)(c.skip_s * c.fs / g.nf), T = nt - skip;
            for (int a = 0; a < cols; a++) {
                int t0 = skip + (int)((int64_t)a * T / cols), t1 = std::max(t0 + 1, skip + (int)((int64_t)(a + 1) * T / cols));
                for (int b = 0; b < rows; b++) {
                    int f0 = (int)((int64_t)b * g.F / rows), f1 = std::max(f0 + 1, (int)((int64_t)(b + 1) * g.F / rows));
                    float mx = 0;
                    for (int t = t0; t < std::min(t1, nt); t++) for (int f = f0; f < std::min(f1, g.F); f++) mx = std::max(mx, g.S[(size_t)t * g.F + f]);
                    image[a * rows + b] = 10 * std::log10(mx + 1e-12f);
                }
            }
        }
        return 0;
    } catch (...) { return 1; }
}

// Viterbi decoder for the Wi-Fi rate-1/2 code. llr > 0 means bit 0.
API void dc_viterbi(const float *llr, int n, uint8_t *out) {
    static int8_t O[64][2][2];
    static std::once_flag once;
    std::call_once(once, [] {
        for (int t = 0; t < 64; t++) for (int i = 0; i < 2; i++) {
            int s = ((t << 1) & 63) | i, r = ((t >> 5) << 6) | s;
            auto par = [](int v) { v ^= v >> 4; v ^= v >> 2; v ^= v >> 1; return v & 1; };
            O[t][i][0] = 1 - 2 * par(r & 0133); O[t][i][1] = 1 - 2 * par(r & 0171);
        }
    });
    std::vector<uint64_t> dec(n);
    float m[64], q[64];
    for (int i = 0; i < 64; i++) m[i] = -1e9f;
    m[0] = 0;
    for (int k = 0; k < n; k++) {
        float a = llr[2 * k], b = llr[2 * k + 1], mx = -1e30f;
        uint64_t d = 0;
        for (int t = 0; t < 64; t++) {
            int p = (t << 1) & 63;
            float u = m[p] + O[t][0][0] * a + O[t][0][1] * b, v = m[p | 1] + O[t][1][0] * a + O[t][1][1] * b;
            if (v > u) { q[t] = v; d |= 1ull << t; } else q[t] = u;
            mx = std::max(mx, q[t]);
        }
        dec[k] = d;
        for (int t = 0; t < 64; t++) m[t] = q[t] - mx;
    }
    int s = (int)(std::max_element(m, m + 64) - m);
    for (int k = n - 1; k >= 0; k--) { out[k] = s >> 5; s = ((s << 1) & 63) | (int)((dec[k] >> s) & 1); }
}
