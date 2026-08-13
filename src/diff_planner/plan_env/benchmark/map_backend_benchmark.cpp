#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Odometry.h>
#include <octomap/OcTree.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <sys/resource.h>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using Vec3 = Eigen::Vector3d;

struct Key {
  int x;
  int y;
  int z;
  bool operator==(const Key& rhs) const { return x == rhs.x && y == rhs.y && z == rhs.z; }
};

struct KeyHash {
  size_t operator()(const Key& k) const {
    uint64_t h = static_cast<uint32_t>(k.x) * 0x9e3779b1U;
    h ^= static_cast<uint32_t>(k.y) * 0x85ebca6bU + (h << 6) + (h >> 2);
    h ^= static_cast<uint32_t>(k.z) * 0xc2b2ae35U + (h << 6) + (h >> 2);
    return static_cast<size_t>(h);
  }
};

struct Config {
  std::string backend = "grid";
  std::string profile = "registered";
  std::string bag;
  std::string out_prefix;
  int frames = 120;
  int max_points = 4000;
  int queries_per_frame = 500;
  double resolution = 0.2;
  Vec3 half_range = Vec3(5.5, 5.5, 2.0);
  double inflation = 0.4;
  double min_ray = 0.3;
  double max_ray = 5.0;
};

struct Frame {
  double stamp = 0.0;
  Vec3 origin = Vec3::Zero();
  std::vector<Vec3> points;
};

struct UpdateSet {
  std::unordered_set<Key, KeyHash> hits;
  std::unordered_set<Key, KeyHash> misses;
};

Key ToKey(const Vec3& p, double resolution) {
  return {static_cast<int>(std::floor(p.x() / resolution)),
          static_cast<int>(std::floor(p.y() / resolution)),
          static_cast<int>(std::floor(p.z() / resolution))};
}

Vec3 KeyCenter(const Key& k, double resolution) {
  return Vec3((k.x + 0.5) * resolution, (k.y + 0.5) * resolution,
              (k.z + 0.5) * resolution);
}

bool InBounds(const Key& k, const Key& lo, const Key& hi) {
  return k.x >= lo.x && k.y >= lo.y && k.z >= lo.z && k.x <= hi.x &&
         k.y <= hi.y && k.z <= hi.z;
}

void BoundsFor(const Vec3& center, const Config& cfg, Key* lo, Key* hi) {
  *lo = ToKey(center - cfg.half_range, cfg.resolution);
  *hi = ToKey(center + cfg.half_range, cfg.resolution);
}

double ElapsedMs(const Clock::time_point& start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

long PeakRssKb() {
  struct rusage usage {};
  getrusage(RUSAGE_SELF, &usage);
  return usage.ru_maxrss;
}

Config ParseArgs(int argc, char** argv) {
  Config cfg;
  for (int i = 1; i < argc; ++i) {
    const std::string arg(argv[i]);
    if (i + 1 >= argc) throw std::invalid_argument("missing value for " + arg);
    const std::string value(argv[++i]);
    if (arg == "--backend") cfg.backend = value;
    else if (arg == "--bag") cfg.bag = value;
    else if (arg == "--profile") cfg.profile = value;
    else if (arg == "--out") cfg.out_prefix = value;
    else if (arg == "--frames") cfg.frames = std::stoi(value);
    else if (arg == "--max-points") cfg.max_points = std::stoi(value);
    else if (arg == "--queries") cfg.queries_per_frame = std::stoi(value);
    else if (arg == "--half-x") cfg.half_range.x() = std::stod(value);
    else if (arg == "--half-y") cfg.half_range.y() = std::stod(value);
    else if (arg == "--half-z") cfg.half_range.z() = std::stod(value);
    else if (arg == "--min-ray") cfg.min_ray = std::stod(value);
    else if (arg == "--max-ray") cfg.max_ray = std::stod(value);
    else throw std::invalid_argument("unknown argument: " + arg);
  }
  if (cfg.backend != "grid" && cfg.backend != "octree")
    throw std::invalid_argument("backend must be grid or octree");
  if (cfg.profile != "registered" && cfg.profile != "agrilira")
    throw std::invalid_argument("profile must be registered or agrilira");
  if (cfg.bag.empty() || cfg.out_prefix.empty())
    throw std::invalid_argument("--bag and --out are required");
  return cfg;
}

std::vector<Vec3> SampleCloud(const sensor_msgs::PointCloud2& cloud, int max_points) {
  std::vector<Vec3> points;
  const size_t count = static_cast<size_t>(cloud.width) * cloud.height;
  if (count == 0) return points;
  const size_t stride = std::max<size_t>(1, (count + max_points - 1) / max_points);
  points.reserve(std::min<size_t>(count, max_points));
  sensor_msgs::PointCloud2ConstIterator<float> ix(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> iy(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> iz(cloud, "z");
  size_t index = 0;
  for (; ix != ix.end(); ++ix, ++iy, ++iz, ++index) {
    if (index % stride != 0 || points.size() >= static_cast<size_t>(max_points)) continue;
    if (std::isfinite(*ix) && std::isfinite(*iy) && std::isfinite(*iz))
      points.emplace_back(*ix, *iy, *iz);
  }
  return points;
}

std::vector<Frame> LoadFrames(const Config& cfg) {
  rosbag::Bag bag;
  bag.open(cfg.bag, rosbag::bagmode::Read);
  const std::vector<std::string> topics =
      cfg.profile == "agrilira"
          ? std::vector<std::string>{"/aircraft_pose_enu", "/rslidar_points"}
          : std::vector<std::string>{"/Odometry", "/cloud_registered"};
  rosbag::View view(bag, rosbag::TopicQuery(topics));
  std::vector<Frame> frames;
  Vec3 latest_origin = Vec3::Zero();
  Eigen::Quaterniond latest_orientation = Eigen::Quaterniond::Identity();
  bool have_odom = false;
  for (const rosbag::MessageInstance& message : view) {
    if (auto odom = message.instantiate<nav_msgs::Odometry>()) {
      latest_origin = Vec3(odom->pose.pose.position.x, odom->pose.pose.position.y,
                           odom->pose.pose.position.z);
      have_odom = true;
      continue;
    }
    if (auto pose = message.instantiate<geometry_msgs::PoseStamped>()) {
      latest_origin = Vec3(pose->pose.position.x, pose->pose.position.y,
                           pose->pose.position.z);
      latest_orientation = Eigen::Quaterniond(
          pose->pose.orientation.w, pose->pose.orientation.x,
          pose->pose.orientation.y, pose->pose.orientation.z).normalized();
      have_odom = true;
      continue;
    }
    auto cloud = message.instantiate<sensor_msgs::PointCloud2>();
    if (!cloud || !have_odom) continue;
    Frame frame;
    frame.stamp = cloud->header.stamp.toSec();
    frame.points = SampleCloud(*cloud, cfg.max_points);
    if (cfg.profile == "agrilira") {
      Eigen::Matrix3d r_bl;
      r_bl << 0.0, 0.0, 1.0,
              0.0, -1.0, 0.0,
              1.0, 0.0, 0.0;
      const Eigen::Matrix3d r_wb = latest_orientation.toRotationMatrix();
      frame.origin = latest_origin;
      for (Vec3& point : frame.points) point = r_wb * r_bl * point + latest_origin;
    } else {
      frame.origin = latest_origin;
    }
    frames.push_back(std::move(frame));
    if (static_cast<int>(frames.size()) >= cfg.frames) break;
  }
  bag.close();
  if (frames.empty()) throw std::runtime_error("no synchronized cloud/odometry frames found");
  return frames;
}

UpdateSet BuildUpdates(const Frame& frame, const Config& cfg, const Key& lo, const Key& hi) {
  UpdateSet updates;
  updates.hits.reserve(frame.points.size());
  updates.misses.reserve(frame.points.size() * 8);
  const octomap::point3d origin(frame.origin.x(), frame.origin.y(), frame.origin.z());
  octomap::OcTreeKey origin_key;
  octomap::OcTree key_converter(cfg.resolution);
  key_converter.coordToKeyChecked(origin, origin_key);
  for (const Vec3& point : frame.points) {
    Vec3 delta = point - frame.origin;
    const double range = delta.norm();
    if (!std::isfinite(range) || range < cfg.min_ray) continue;
    bool hit = range <= cfg.max_ray;
    Vec3 endpoint = point;
    if (!hit) endpoint = frame.origin + delta * (cfg.max_ray / range);
    const Key endpoint_key = ToKey(endpoint, cfg.resolution);
    if (hit && InBounds(endpoint_key, lo, hi)) updates.hits.insert(endpoint_key);

    octomap::KeyRay ray;
    if (!key_converter.computeRayKeys(origin,
          octomap::point3d(endpoint.x(), endpoint.y(), endpoint.z()), ray)) continue;
    for (const octomap::OcTreeKey& octo_key : ray) {
      const octomap::point3d center = key_converter.keyToCoord(octo_key);
      const Key key = ToKey(Vec3(center.x(), center.y(), center.z()), cfg.resolution);
      if (InBounds(key, lo, hi)) updates.misses.insert(key);
    }
  }
  for (const Key& key : updates.hits) updates.misses.erase(key);
  return updates;
}

class Backend {
 public:
  explicit Backend(const Config& cfg) : cfg_(cfg), inflation_cells_(std::ceil(cfg.inflation / cfg.resolution)) {}
  virtual ~Backend() = default;
  virtual void Update(const UpdateSet& updates, const Key& lo, const Key& hi) = 0;
  virtual bool Occupied(const Key& key) const = 0;
  virtual size_t Nodes() const = 0;
  virtual size_t BytesEstimate() const = 0;
  virtual bool Inflated(const Key& key) const {
    for (int dx = -inflation_cells_; dx <= inflation_cells_; ++dx)
      for (int dy = -inflation_cells_; dy <= inflation_cells_; ++dy)
        for (int dz = -inflation_cells_; dz <= inflation_cells_; ++dz)
          if (Occupied({key.x + dx, key.y + dy, key.z + dz})) return true;
    return false;
  }
 protected:
  Config cfg_;
  int inflation_cells_;
};

class DenseGrid final : public Backend {
 public:
  explicit DenseGrid(const Config& cfg) : Backend(cfg) {
    dims_ = {(int)std::ceil(2.0 * cfg.half_range.x() / cfg.resolution) + 1,
             (int)std::ceil(2.0 * cfg.half_range.y() / cfg.resolution) + 1,
             (int)std::ceil(2.0 * cfg.half_range.z() / cfg.resolution) + 1};
    const size_t n = static_cast<size_t>(dims_.x) * dims_.y * dims_.z;
    logodds_.assign(n, unknown_);
    tags_.assign(n, {std::numeric_limits<int>::min(), 0, 0});
    inflated_.assign(n, 0);
  }

  void Update(const UpdateSet& updates, const Key& lo, const Key& hi) override {
    lo_ = lo;
    hi_ = hi;
    for (const Key& k : updates.misses) Apply(k, miss_update_);
    for (const Key& k : updates.hits) Apply(k, hit_update_);
    std::fill(inflated_.begin(), inflated_.end(), 0);
    occupied_nodes_ = 0;
    for (size_t i = 0; i < logodds_.size(); ++i) {
      if (!InBounds(tags_[i], lo_, hi_) || logodds_[i] < inflated_occupied_threshold_) continue;
      ++occupied_nodes_;
      const Key& k = tags_[i];
      for (int dx = -inflation_cells_; dx <= inflation_cells_; ++dx)
        for (int dy = -inflation_cells_; dy <= inflation_cells_; ++dy)
          for (int dz = -inflation_cells_; dz <= inflation_cells_; ++dz) {
            Key n{k.x + dx, k.y + dy, k.z + dz};
            if (InBounds(n, lo_, hi_)) inflated_[Address(n)] = 1;
          }
    }
  }

  bool Occupied(const Key& key) const override {
    if (!InBounds(key, lo_, hi_)) return false;
    const size_t id = Address(key);
    return tags_[id] == key && logodds_[id] > raw_occupied_threshold_;
  }

  bool InflatedCached(const Key& key) const {
    return InBounds(key, lo_, hi_) && inflated_[Address(key)] != 0;
  }

  size_t Nodes() const override { return occupied_nodes_; }
  size_t BytesEstimate() const override {
    return logodds_.capacity() * sizeof(double) + tags_.capacity() * sizeof(Key) +
           inflated_.capacity() * sizeof(uint8_t);
  }

 private:
  size_t Address(const Key& k) const {
    auto mod = [](int value, int dim) { int m = value % dim; return m < 0 ? m + dim : m; };
    return (static_cast<size_t>(mod(k.x, dims_.x)) * dims_.y + mod(k.y, dims_.y)) * dims_.z +
           mod(k.z, dims_.z);
  }
  void Apply(const Key& k, double update) {
    if (!InBounds(k, lo_, hi_)) return;
    const size_t id = Address(k);
    if (!(tags_[id] == k)) {
      tags_[id] = k;
      logodds_[id] = unknown_;
    }
    logodds_[id] = std::max(clamp_min_, std::min(clamp_max_, logodds_[id] + update));
  }
  Key dims_{0, 0, 0};
  Key lo_{0, 0, 0};
  Key hi_{-1, -1, -1};
  std::vector<double> logodds_;
  std::vector<Key> tags_;
  std::vector<uint8_t> inflated_;
  size_t occupied_nodes_ = 0;
  const double unknown_ = -1.38629436112;         // logit(0.2)
  const double hit_update_ = 1.38629436112;       // logit(0.8)
  const double miss_update_ = -0.405465108108;    // logit(0.4)
  const double clamp_min_ = -1.99243016469;        // logit(0.12)
  const double clamp_max_ = 3.47609868984;         // logit(0.97)
  const double raw_occupied_threshold_ = 1.38629436112;       // logit(0.80)
  const double inflated_occupied_threshold_ = 1.73460105539;  // logit(0.85)
};

class PureOctree final : public Backend {
 public:
  explicit PureOctree(const Config& cfg) : Backend(cfg), tree_(cfg.resolution) {
    tree_.setClampingThresMin(0.12);
    tree_.setClampingThresMax(0.97);
    tree_.setOccupancyThres(0.85);
    tree_.setProbHit(0.8);
    tree_.setProbMiss(0.4);
  }

  void Update(const UpdateSet& updates, const Key& lo, const Key& hi) override {
    lo_ = lo;
    hi_ = hi;
    std::vector<octomap::OcTreeKey> remove;
    for (auto it = tree_.begin_leafs(), end = tree_.end_leafs(); it != end; ++it) {
      const Key key = ToKey(Vec3(it.getX(), it.getY(), it.getZ()), cfg_.resolution);
      if (!InBounds(key, lo_, hi_)) remove.push_back(it.getKey());
    }
    for (const auto& key : remove) tree_.deleteNode(key);
    for (const Key& k : updates.misses) Apply(k, miss_update_);
    for (const Key& k : updates.hits) Apply(k, hit_update_);
    tree_.updateInnerOccupancy();
  }

  bool Occupied(const Key& key) const override {
    if (!InBounds(key, lo_, hi_)) return false;
    const Vec3 p = KeyCenter(key, cfg_.resolution);
    const octomap::OcTreeNode* node = tree_.search(p.x(), p.y(), p.z());
    return node && node->getLogOdds() > raw_occupied_threshold_;
  }

  bool Inflated(const Key& key) const override {
    for (int dx = -inflation_cells_; dx <= inflation_cells_; ++dx)
      for (int dy = -inflation_cells_; dy <= inflation_cells_; ++dy)
        for (int dz = -inflation_cells_; dz <= inflation_cells_; ++dz) {
          const Key neighbor{key.x + dx, key.y + dy, key.z + dz};
          if (!InBounds(neighbor, lo_, hi_)) continue;
          const Vec3 p = KeyCenter(neighbor, cfg_.resolution);
          const octomap::OcTreeNode* node = tree_.search(p.x(), p.y(), p.z());
          if (node && node->getLogOdds() >= inflated_occupied_threshold_) return true;
        }
    return false;
  }

  size_t Nodes() const override { return tree_.size(); }
  size_t BytesEstimate() const override { return tree_.memoryUsage(); }

 private:
  void Apply(const Key& key, double update) {
    const Vec3 p = KeyCenter(key, cfg_.resolution);
    octomap::OcTreeNode* node = tree_.search(p.x(), p.y(), p.z());
    if (!node) {
      node = tree_.updateNode(p.x(), p.y(), p.z(), false, true);
      node->setLogOdds(clamp_min_log_);
    }
    tree_.updateNode(p.x(), p.y(), p.z(), static_cast<float>(update), true);
  }
  octomap::OcTree tree_;
  Key lo_{0, 0, 0};
  Key hi_{-1, -1, -1};
  const float clamp_min_log_ = -1.99243016469f;
  const double hit_update_ = 1.38629436112;
  const double miss_update_ = -0.405465108108;
  const double raw_occupied_threshold_ = 1.38629436112;
  const double inflated_occupied_threshold_ = 1.73460105539;
};

}  // namespace

int main(int argc, char** argv) {
  try {
    const Config cfg = ParseArgs(argc, argv);
    std::cerr << "loading bag frames...\n";
    const std::vector<Frame> frames = LoadFrames(cfg);
    std::unique_ptr<Backend> backend;
    DenseGrid* dense = nullptr;
    if (cfg.backend == "grid") {
      auto grid = std::unique_ptr<DenseGrid>(new DenseGrid(cfg));
      dense = grid.get();
      backend = std::move(grid);
    } else {
      backend.reset(new PureOctree(cfg));
    }

    std::ofstream frame_csv(cfg.out_prefix + "_frames.csv");
    std::ofstream query_csv(cfg.out_prefix + "_queries.csv");
    frame_csv << "backend,frame,stamp,points,hits,misses,raycast_ms,update_ms,raw_query_ms,inflated_query_ms,nodes,bytes_estimate,peak_rss_kb\n";
    query_csv << "backend,frame,query_id,kind,x,y,z,occupied\n";
    std::mt19937 rng(20260812);

    for (size_t frame_id = 0; frame_id < frames.size(); ++frame_id) {
      const Frame& frame = frames[frame_id];
      Key lo, hi;
      BoundsFor(frame.origin, cfg, &lo, &hi);
      auto start = Clock::now();
      const UpdateSet updates = BuildUpdates(frame, cfg, lo, hi);
      const double raycast_ms = ElapsedMs(start);
      start = Clock::now();
      backend->Update(updates, lo, hi);
      const double update_ms = ElapsedMs(start);

      std::uniform_int_distribution<int> qx(lo.x, hi.x);
      std::uniform_int_distribution<int> qy(lo.y, hi.y);
      std::uniform_int_distribution<int> qz(lo.z, hi.z);
      std::vector<Key> queries;
      queries.reserve(cfg.queries_per_frame);
      for (int q = 0; q < cfg.queries_per_frame; ++q) queries.push_back({qx(rng), qy(rng), qz(rng)});

      std::vector<uint8_t> raw(queries.size()), inflated(queries.size());
      start = Clock::now();
      for (size_t q = 0; q < queries.size(); ++q) raw[q] = backend->Occupied(queries[q]);
      const double raw_ms = ElapsedMs(start);
      start = Clock::now();
      for (size_t q = 0; q < queries.size(); ++q) {
        inflated[q] = dense ? dense->InflatedCached(queries[q]) : backend->Inflated(queries[q]);
      }
      const double inflated_ms = ElapsedMs(start);

      for (size_t q = 0; q < queries.size(); ++q) {
        const Key& k = queries[q];
        query_csv << cfg.backend << ',' << frame_id << ',' << q << ",raw," << k.x << ',' << k.y << ',' << k.z << ',' << int(raw[q]) << '\n';
        query_csv << cfg.backend << ',' << frame_id << ',' << q << ",inflated," << k.x << ',' << k.y << ',' << k.z << ',' << int(inflated[q]) << '\n';
      }
      frame_csv << cfg.backend << ',' << frame_id << ',' << std::setprecision(12) << frame.stamp << ','
                << frame.points.size() << ',' << updates.hits.size() << ',' << updates.misses.size() << ','
                << raycast_ms << ',' << update_ms << ',' << raw_ms << ',' << inflated_ms << ','
                << backend->Nodes() << ',' << backend->BytesEstimate() << ',' << PeakRssKb() << '\n';
      std::cerr << "\r" << cfg.backend << " frame " << (frame_id + 1) << '/' << frames.size() << std::flush;
    }
    std::cerr << "\nwritten " << cfg.out_prefix << "_{frames,queries}.csv\n";
  } catch (const std::exception& error) {
    std::cerr << "benchmark error: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
