// Included only by a disposable, file-fed copy of R/v5 laserMapping.cpp.
// The observation schedule is fixed. Never feed a live executor from here.
#include <rclcpp/serialization.hpp>
#include <iomanip>
#include <map>

namespace offline_trace {
using Cloud = sensor_msgs::msg::PointCloud2;
using Imu = sensor_msgs::msg::Imu;
using Observation = rover_wheel::Observation;
using Stamp = int64_t;

struct Replay {
    std::ifstream imu{"imu.txt"}, scans{"scans.txt"};
    std::ofstream out{"trace.txt"};
    std::map<Stamp, double> weights;
    std::map<Stamp, Observation> rest;
    rover_wheel::Config config;
    Stamp last = 0;
    Replay() {
        if (!imu || !scans || !out) throw std::runtime_error("missing replay files");
        out << std::setprecision(17);
        config.scan_lateral = true; // verified identity mount, no lever arm
        std::ifstream journal("updates.txt");
        Stamp t;
        double weight;
        int applied, repeat;
        while (journal >> t >> weight >> applied) {
            weights.emplace(t, weight);
            if (!applied) continue;
            Observation o;
            o.stamp = t;
            o.kind = Observation::Rest;
            auto &q = o.quiet;
            if (!(journal >> o.speed >> o.variance >> q.duration >> q.spread
                          >> q.mean.x() >> q.mean.y() >> q.mean.z() >> repeat))
                throw std::runtime_error("bad rest observation");
            q.repeat_scan = repeat;
            rest.emplace(t, o);
        }
        if (!journal.eof() || rest.empty()) throw std::runtime_error("bad schedule");
    }

    bool next() {
        Stamp stamp, original;
        std::string file;
        if (!(scans >> stamp >> original >> file)) return false;
        // Supply lookahead for the estimator's floating stamp conversion.
        while (last < stamp + 2000000) {
            auto m = std::make_shared<Imu>();
            auto &a = m->linear_acceleration;
            auto &w = m->angular_velocity;
            if (!(imu >> last >> a.x >> a.y >> a.z >> w.x >> w.y >> w.z))
                throw std::runtime_error("incomplete IMU stream");
            m->header.stamp = rclcpp::Time(last);
            imu_cbk(m);
        }
        std::ifstream raw("/clouds/" + file, std::ios::binary | std::ios::ate);
        if (!raw || raw.tellg() <= 0) throw std::runtime_error("missing cloud");
        const size_t size = raw.tellg();
        rclcpp::SerializedMessage data(size);
        auto &buffer = data.get_rcl_serialized_message();
        raw.seekg(0);
        raw.read(reinterpret_cast<char *>(buffer.buffer), size);
        if (!raw) throw std::runtime_error("short cloud");
        buffer.buffer_length = size;
        auto cloud = std::make_shared<Cloud>();
        rclcpp::Serialization<Cloud>().deserialize_message(&data, cloud.get());
        if (rclcpp::Time(cloud->header.stamp).nanoseconds() != original)
            throw std::runtime_error("unexpected source stamp");
        if (original != stamp) cloud->header.stamp = rclcpp::Time(stamp);
        standard_pcl_cbk(cloud);
        return true;
    }

    Stamp boundary() const { return std::llround(time_current * 1000.) * 1000000LL; }
    double weight() const { return weights.at(boundary()); }
    Observation observation() const {
        auto it = rest.find(boundary());
        return it == rest.end() ? Observation{} : it->second;
    }

    void snapshot(const char *stage) {
        const auto &s = kf_input.x_;
        auto rotation = s.rot.normalized().toRotationMatrix();
        const auto p = kf_input.get_P();
        out << boundary() << ' ' << stage << ' ' << weight();
        auto write = [&](const auto &block) {
            for (int i = 0; i < block.rows(); ++i)
                for (int j = 0; j < block.cols(); ++j) out << ' ' << block(i,j);
        };
        write(s.pos); write(s.vel); write(rotation);
        write(s.bg); write(s.ba); write(s.gravity); write(p);
        out << '\n';
        if (!out) throw std::runtime_error("trace write failed");
    }
};
} // namespace offline_trace
