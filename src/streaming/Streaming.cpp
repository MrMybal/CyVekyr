// NavInvoker (predictive cone) and TileStreamer (async / deterministic).
#include <CyInsightLib/Macros.hpp>

#include "cyvekyr/streaming/NavInvoker.h"
#include "cyvekyr/streaming/TileStreamer.h"

#include "cyvekyr/geometry/GravityField.h"

#include <cyskalyr/core/Math.h>
#include <cyskalyr/core/Angle.h>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <map>
#include <mutex>
#include <optional>
#include <set>
#include <thread>

using cysokl::u8;
using cysokl::u32;
using cyskalyr::DVec3;

namespace cyvekyr {

namespace {
CYI_COUNTER_DEFINE(pendingTiles, "CyVekyr.Streaming.pending", "tiles");
CYI_COUNTER_DEFINE(inFlightTiles, "CyVekyr.Streaming.in_flight", "tiles");
CYI_COUNTER_DEFINE(committedTiles, "CyVekyr.Streaming.committed", "tiles");
}

// ---------------------------------------------------------------------------------------------
// NavInvoker
// ---------------------------------------------------------------------------------------------
double NavInvoker::lookAheadDistance() const {
    const double v = speed();
    if (v <= desc_.predictiveSpeedThreshold) return 0.0;
    const double decel = std::max(10.0, desc_.maxDeceleration);
    return v * desc_.lookAheadSeconds + (v * v) / (2.0 * decel);
}

u8 NavInvoker::resolutionLevel(u8 maxLevel) const {
    const double v = speed();
    if (v <= desc_.predictiveSpeedThreshold || desc_.levelSpeedStep <= 0.0) return 0;
    const double r = v / desc_.levelSpeedStep;
    if (r < 2.0) return 0;
    const int l = cyskalyr::floorToInt(cyskalyr::log2(r));
    return static_cast<u8>(std::clamp(l, 0, static_cast<int>(maxLevel)));
}

double NavInvoker::coneHalfAngleRad() const {
    const double v = std::max(speed(), 0.1);
    const double base = cyskalyr::radians(desc_.coneHalfAngleDeg);
    // Narrower cone when faster (turning ability shrinks relative to distance).
    const double ratio = std::clamp(desc_.predictiveSpeedThreshold / v, 0.25, 1.0);
    return base * ratio;
}

void NavInvoker::collectRequests(const INavDomain& domain, std::vector<TileRequest>& out) const {
    if (!(desc_.domainMask & (1u << static_cast<u32>(domain.kind())))) return;
    const u8 level = resolutionLevel(domain.maxLevel());
    const double step = domain.tileSize(level) * 0.5;
    const double v = speed();
    const double invSpeed = 1.0 / std::max(v, 100.0);
    std::map<TileKey, float> best;
    auto add = [&](const DVec3& p) {
        const TileKey k = domain.tileAt(p, level);
        if (!domain.tileInWorld(k)) return;
        const float pr = static_cast<float>(distance(desc_.position, p) * invSpeed) + desc_.priorityBias;
        auto it = best.find(k);
        if (it == best.end() || pr < it->second) best[k] = pr;
    };
    const bool planar = domain.planarTiling();
    const TangentFrame tf = makeTangentFrame(domain.upAt(desc_.position), desc_.velocity);
    // Near disc (planar) or sphere.
    const double r = desc_.radius;
    const int n = cyskalyr::ceilToInt(r / step);
    for (int a = -n; a <= n; ++a) {
        for (int b = -n; b <= n; ++b) {
            if (planar) {
                const double x = a * step, z = b * step;
                if (x * x + z * z > r * r + step * step) continue;
                add(desc_.position + tf.right * x + tf.forward * z);
            } else {
                for (int c = -n; c <= n; ++c) {
                    const double x = a * step, y = b * step, z = c * step;
                    if (x * x + y * y + z * z > r * r + step * step) continue;
                    add(desc_.position + DVec3{x, y, z});
                }
            }
        }
    }
    // Predictive forward cone / capsule.
    if (isPredictive()) {
        DVec3 dir = planar ? projectOnPlane(desc_.velocity, tf.up) : desc_.velocity;
        dir = normalizeOr(dir, DVec3{}, 1e-300);
        if (lengthSquared(dir) > 0.5) {
            const TangentFrame cf = makeTangentFrame(dir, planar ? tf.up : DVec3{0, 0, 1});
            const double look = lookAheadDistance();
            const double tanA = cyskalyr::tan(coneHalfAngleRad());
            for (double d = 0.0; d <= look + 1e-7; d += step) {
                const double rad = std::max(step * 0.5, r * 0.5 + d * tanA);
                const int m = cyskalyr::ceilToInt(rad / step);
                const DVec3 c = desc_.position + dir * d;
                for (int a = -m; a <= m; ++a) {
                    if (planar) {
                        add(c + cross(tf.up, dir) * (a * step));
                    } else {
                        for (int b = -m; b <= m; ++b) {
                            const double x = a * step, y = b * step;
                            if (x * x + y * y > rad * rad + step * step) continue;
                            add(c + cf.right * x + cf.forward * y);
                        }
                    }
                }
            }
        }
    }
    const std::size_t base = out.size();
    for (const auto& [k, p] : best) out.push_back({domain.kind(), k, p});
    std::sort(out.begin() + static_cast<std::ptrdiff_t>(base), out.end());
}

// ---------------------------------------------------------------------------------------------
// TileStreamer
// ---------------------------------------------------------------------------------------------
namespace {
using SlotKey = std::pair<u8, TileKey>;
}

struct TileStreamer::Impl {
    TileStreamerConfig cfg;
    IJobSystem* jobs;
    std::vector<INavDomain*> domains;
    std::vector<std::optional<NavInvoker>> invokers;
    struct Explicit {
        LocomotionDomain d;
        TileKey k;
        float priority;
        double expires;
    };
    std::vector<Explicit> explicitReqs;
    std::map<SlotKey, double> lastWanted;
    std::vector<TileRequest> wanted;
    TileStreamerStats stats;
    double now = 0.0;

    // Async machinery.
    struct Job {
        INavDomain* domain;
        TileKey key;
    };
    struct Done {
        INavDomain* domain;
        std::unique_ptr<TileBuildData> data;
    };
    std::vector<std::thread> workers;
    std::mutex m;
    std::condition_variable cv;
    std::deque<Job> queue;
    std::vector<Done> done;
    std::set<SlotKey> inFlight;
    std::condition_variable idle; ///< a build has ended
    u32 building = 0;
    bool quit = false;

    INavDomain* domainOf(LocomotionDomain d) const {
        for (INavDomain* x : domains) {
            if (x->kind() == d) return x;
        }
        return nullptr;
    }

    void workerMain() {
        CYI_THREAD_NAME("CyVekyr.TileBuilder");
        for (;;) {
            Job job{};
            {
                std::unique_lock<std::mutex> lock(m);
                cv.wait(lock, [&] { return quit || !queue.empty(); });
                if (quit) return;
                job = queue.front();
                queue.pop_front();
                ++building;
            }
            auto data = job.domain->buildTile(job.key);
            {
                std::lock_guard<std::mutex> lock(m);
                done.push_back({job.domain, std::move(data)});
                --building;
            }
            idle.notify_all();
        }
    }

    void startWorkers() {
        if (cfg.deterministic || !workers.empty()) return;
        const u32 n = std::max(1u, cfg.workerThreads);
        for (u32 i = 0; i < n; ++i) workers.emplace_back([this] { workerMain(); });
    }

    void stopWorkers() {
        {
            std::lock_guard<std::mutex> lock(m);
            quit = true;
        }
        cv.notify_all();
        for (auto& t : workers) t.join();
        workers.clear();
    }

    void collectWanted() {
        CYI_SCOPE("CyVekyr.Streaming.collectWanted");
        wanted.clear();
        std::map<SlotKey, float> best;
        std::vector<TileRequest> tmp;
        for (INavDomain* d : domains) {
            for (const auto& inv : invokers) {
                if (!inv) continue;
                tmp.clear();
                inv->collectRequests(*d, tmp);
                for (const auto& r : tmp) {
                    const SlotKey sk{static_cast<u8>(r.domain), r.key};
                    auto it = best.find(sk);
                    if (it == best.end() || r.priority < it->second) best[sk] = r.priority;
                }
            }
        }
        explicitReqs.erase(std::remove_if(explicitReqs.begin(), explicitReqs.end(), [&](const Explicit& e) { return e.expires < now; }),
                           explicitReqs.end());
        for (const auto& e : explicitReqs) {
            if (!domainOf(e.d)) continue;
            const SlotKey sk{static_cast<u8>(e.d), e.k};
            auto it = best.find(sk);
            if (it == best.end() || e.priority < it->second) best[sk] = e.priority;
        }
        for (const auto& [sk, p] : best) {
            wanted.push_back({static_cast<LocomotionDomain>(sk.first), sk.second, p});
            lastWanted[sk] = now;
        }
        std::sort(wanted.begin(), wanted.end());
    }

    void commitDone() {
        CYI_SCOPE("CyVekyr.Streaming.commitDone");
        std::vector<Done> ready;
        {
            std::lock_guard<std::mutex> lock(m);
            ready.swap(done);
        }
        if (ready.empty()) return;
        std::sort(ready.begin(), ready.end(), [](const Done& a, const Done& b) {
            if (a.domain->kind() != b.domain->kind()) return a.domain->kind() < b.domain->kind();
            return a.data->key < b.data->key;
        });
        const auto t0 = std::chrono::steady_clock::now();
        std::size_t i = 0;
        u32 commits = 0;
        for (; i < ready.size(); ++i) {
            if (commits >= cfg.maxCommitsPerUpdate) break;
            if (commits > 0 && std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count() >= cfg.commitBudgetMs) break;
            Done& d = ready[i];
            inFlight.erase({static_cast<u8>(d.domain->kind()), d.data->key});
            stats.maxBuildMs = std::max(stats.maxBuildMs, d.data->buildMs);
            ++stats.built;
            d.domain->commitTile(std::move(d.data));
            ++stats.committed;
            ++commits;
        }
        if (i < ready.size()) {
            std::lock_guard<std::mutex> lock(m);
            for (; i < ready.size(); ++i) done.push_back(std::move(ready[i]));
        }
        stats.lastCommitMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }

    void schedule() {
        CYI_SCOPE("CyVekyr.Streaming.schedule");
        stats.pending = 0;
        std::vector<Job> toBuild;
        // Tiles whose geometry has changed: at their priority when they are wanted, else after the others.
        std::set<SlotKey> outdated;
        std::vector<TileKey> keys;
        for (const INavDomain* d : domains) {
            keys.clear();
            d->outdatedTiles(keys);
            for (const TileKey& k : keys) outdated.insert({static_cast<u8>(d->kind()), k});
        }
        std::vector<TileRequest> missing;
        for (const auto& r : wanted) {
            const INavDomain* d = domainOf(r.domain);
            if (d && (outdated.erase({static_cast<u8>(r.domain), r.key}) != 0 || !d->isTileBuilt(r.key))) missing.push_back(r);
        }
        for (const auto& [kind, k] : outdated) missing.push_back({static_cast<LocomotionDomain>(kind), k, 0.0f});
        for (const auto& r : missing) {
            INavDomain* d = domainOf(r.domain);
            const SlotKey sk{static_cast<u8>(r.domain), r.key};
            if (inFlight.count(sk)) continue;
            ++stats.pending;
            if (cfg.deterministic) {
                if (toBuild.size() < cfg.maxBuildsPerUpdate) toBuild.push_back({d, r.key});
            } else if (inFlight.size() < cfg.maxInFlight) {
                inFlight.insert(sk);
                std::lock_guard<std::mutex> lock(m);
                queue.push_back({d, r.key});
                cv.notify_one();
            }
        }
        if (cfg.deterministic && !toBuild.empty()) {
            std::vector<std::unique_ptr<TileBuildData>> results(toBuild.size());
            IJobSystem& js = jobs ? *jobs : defaultSerialJobSystem();
            js.parallelFor(static_cast<u32>(toBuild.size()), 1, [&](u32 b, u32 e, u32) {
                for (u32 i = b; i < e; ++i) results[i] = toBuild[i].domain->buildTile(toBuild[i].key);
            });
            for (std::size_t i = 0; i < toBuild.size(); ++i) {
                stats.maxBuildMs = std::max(stats.maxBuildMs, results[i]->buildMs);
                toBuild[i].domain->commitTile(std::move(results[i]));
                ++stats.built;
                ++stats.committed;
            }
            stats.pending -= static_cast<u32>(toBuild.size());
        }
        stats.inFlight = static_cast<u32>(inFlight.size());
        stats.wanted = static_cast<u32>(wanted.size());
    }

    void evict() {
        CYI_SCOPE("CyVekyr.Streaming.evict");
        u32 evicted = 0;
        std::vector<TileKey> keys;
        for (INavDomain* d : domains) {
            keys.clear();
            d->builtTiles(keys);
            for (const TileKey& k : keys) {
                if (evicted >= cfg.maxEvictionsPerUpdate) return;
                auto it = lastWanted.find({static_cast<u8>(d->kind()), k});
                if (it == lastWanted.end()) continue; // not managed by the streamer
                if (now - it->second <= cfg.evictAfterSeconds) continue;
                d->evictTile(k);
                lastWanted.erase(it);
                ++stats.evicted;
                ++evicted;
            }
        }
    }
};

TileStreamer::TileStreamer(const TileStreamerConfig& config, IJobSystem* jobs) : impl_(std::make_unique<Impl>()) {
    impl_->cfg = config;
    impl_->jobs = jobs;
}

TileStreamer::~TileStreamer() { impl_->stopWorkers(); }

void TileStreamer::addDomain(INavDomain* domain) {
    if (domain) impl_->domains.push_back(domain);
}

u32 TileStreamer::addInvoker(const NavInvokerDesc& desc) {
    impl_->invokers.emplace_back(NavInvoker(desc));
    return static_cast<u32>(impl_->invokers.size());
}

void TileStreamer::updateInvoker(u32 id, const DVec3& position, const DVec3& velocity) {
    if (id == 0 || id > impl_->invokers.size() || !impl_->invokers[id - 1]) return;
    impl_->invokers[id - 1]->setMotion(position, velocity);
}

void TileStreamer::setInvokerDesc(u32 id, const NavInvokerDesc& desc) {
    if (id == 0 || id > impl_->invokers.size() || !impl_->invokers[id - 1]) return;
    impl_->invokers[id - 1]->setDesc(desc);
}

void TileStreamer::removeInvoker(u32 id) {
    if (id == 0 || id > impl_->invokers.size()) return;
    impl_->invokers[id - 1].reset();
}

const NavInvoker* TileStreamer::invoker(u32 id) const {
    if (id == 0 || id > impl_->invokers.size() || !impl_->invokers[id - 1]) return nullptr;
    return &*impl_->invokers[id - 1];
}

void TileStreamer::requestTiles(LocomotionDomain domain, const std::vector<TileKey>& keys, float priority, double ttl) {
    for (const auto& k : keys) {
        bool merged = false;
        for (auto& e : impl_->explicitReqs) {
            if (e.d == domain && e.k == k) {
                e.priority = std::min(e.priority, priority);
                e.expires = std::max(e.expires, impl_->now + ttl);
                merged = true;
                break;
            }
        }
        if (!merged) impl_->explicitReqs.push_back({domain, k, priority, impl_->now + ttl});
    }
}

void TileStreamer::update(double dt) {
    CYI_SCOPE("CyVekyr.TileStreamer.update");

    Impl& s = *impl_;
    s.now += dt;
    s.startWorkers();
    for (INavDomain* d : s.domains) (void)d->syncGeometry();
    s.collectWanted();
    s.commitDone();
    s.schedule();
    s.evict();
    CYI_COUNTER_SET(pendingTiles, s.stats.pending);
    CYI_COUNTER_SET(inFlightTiles, s.stats.inFlight);
    CYI_COUNTER_SET(committedTiles, s.stats.committed);
}

void TileStreamer::flush(double maxSeconds) {
    CYI_SCOPE("CyVekyr.TileStreamer.flush");

    const auto t0 = std::chrono::steady_clock::now();
    for (;;) {
        update(0.0);
        bool idle = false;
        {
            std::lock_guard<std::mutex> lock(impl_->m);
            idle = impl_->stats.pending == 0 && impl_->inFlight.empty() && impl_->done.empty();
        }
        if (idle) return;
        if (std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count() > maxSeconds) return;
        if (!impl_->cfg.deterministic) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
}

void TileStreamer::waitForBuilds() {
    CYI_SCOPE("CyVekyr.TileStreamer.waitForBuilds");

    std::unique_lock<std::mutex> lock(impl_->m);
    for (const Impl::Job& j : impl_->queue) impl_->inFlight.erase({static_cast<u8>(j.domain->kind()), j.key});
    impl_->queue.clear();
    impl_->idle.wait(lock, [&] { return impl_->building == 0; });
}

const TileStreamerStats& TileStreamer::stats() const noexcept { return impl_->stats; }
const std::vector<TileRequest>& TileStreamer::wanted() const noexcept { return impl_->wanted; }

} // namespace cyvekyr
