/**
* This file is part of ROG-Map
*
* Copyright 2024 Yunfan REN, MaRS Lab, University of Hong Kong, <mars.hku.hk>
* Developed by Yunfan REN <renyf at connect dot hku dot hk>
* for more information see <https://github.com/hku-mars/ROG-Map>.
* If you use this code, please cite the respective publications as
* listed on the above website.
*
* ROG-Map is free software: you can redistribute it and/or modify
* it under the terms of the GNU Lesser General Public License as published by
* the Free Software Foundation, either version 3 of the License, or
* (at your option) any later version.
*
* ROG-Map is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
* GNU General Public License for more details.
*
* You should have received a copy of the GNU Lesser General Public License
* along with ROG-Map. If not, see <http://www.gnu.org/licenses/>.
*/


#pragma once

#include <chrono>
#include <cstddef>
#include <functional>
#include <list>
#include <mutex>
#include <optional>
#include <queue>
#include <unordered_map>
#include <utility>
#include <ly_sensing/rog_map/inf_map.h>
#include <ly_sensing/rog_map/free_cnt_map.h>
#include <ly_sensing/rog_map/esdf_map.h>
#include <ly_sensing/utils/raycaster.h>

namespace rog_map {

    /*
    管理占据 log-odds、raycasting 缓存与状态变化，
    并协调各子地图；继承 `SlidingMap`
    */
    enum class UpdateResult { Rejected, Buffered, WindowShifted, Committed };

    class ProbMap : public SlidingMap {
    public:
        EIGEN_MAKE_ALIGNED_OPERATOR_NEW
        typedef std::shared_ptr<ProbMap> Ptr;

        /// 节点或调用方时钟；未就绪时返回 nullopt。空函数使用 steady_clock。
        using FadingClock = std::function<std::optional<std::chrono::nanoseconds>()>;

        ProbMap() = default;
        ~ProbMap() = default;

        void initProbMap();

        bool isOccupied(const Vec3f &pos) const;

        bool isUnknown(const Vec3f &pos) const;

        bool isKnownFree(const Vec3f &pos) const;

        bool isOccupiedInflate(const Vec3f &pos) const;

        bool isUnknownInflate(const Vec3f &pos) const;

        bool isKnownFreeInflate(const Vec3f & pos) const;

        /// 查询地图系体素是否为未知、且相邻于已知自由体素。
        bool isFrontier(const Vec3f &pos) const;

        bool isFrontier(const Vec3i &id_g) const;

        // Query result
        /// 返回离散栅格状态；窗口外返回 OUT_OF_MAP。
        GridType getGridType(const Vec3i &id_g) const;

        GridType getGridType(const Vec3f &pos) const;

        GridType getInfGridType(const Vec3f &pos) const;

        double getMapValue(const Vec3f &pos) const;

        /// 在地图系 AABB（m）内输出 OCCUPIED / UNKNOWN / FRONTIER 的体素中心。
        void boxSearch(const Vec3f &_box_min, const Vec3f &_box_max,
                       const GridType &gt, vec_E<Vec3f> &out_points) const;

        /// 查询局部窗口内膨胀层的占据/未知体素中心；未知层需要启用未知膨胀。
        void boxSearchInflate(const Vec3f &box_min, const Vec3f &box_max,
                              const GridType &gt, vec_E<Vec3f> &out_points) const;

        void boundBoxByLocalMap(Vec3f &box_min, Vec3f &box_max) const;

        Vec3f getLocalMapOrigin() const;

        Vec3f getLocalMapSize() const;

        double getResolution() const{
            return sc_.resolution;
        }

        double getInfResolution()const {
            return inf_map_->getResolution();
        }

        void updateOccPointCloud(const PointCloud &input_cloud);

        void writeTimeConsumingToLog(std::ofstream &log_file);

        void writeMapInfoToLog(std::ofstream &log_file);

        /// 用地图系点云和雷达位姿更新概率图；返回拒绝、待提交、仅滑动或已提交。
        UpdateResult updateProbMap(const PointCloud &cloud, const Pose &pose);

        /// 将过期占据体素恢复为未知，返回处理数量；须与更新及查询串行调用。
        std::size_t expireObstacles();

    protected:
        explicit ProbMap(FadingClock clock) : fading_clock_(std::move(clock)) {}

        /// 点云、跟踪位置与可选的射线原点均在地图系（m）。无原点时不做近场初始化。
        UpdateResult updateProbMap(const PointCloud &cloud, const Vec3f &tracking_position,
                                   const std::optional<Vec3f> &ray_origin);
        rog_map::Config cfg_;
        InfMap::Ptr inf_map_;
        FreeCntMap::Ptr fcnt_map_;
        ESDFMap::Ptr esdf_map_;
        /// Spherical neighborhood lookup table
        std::vector<float> occupancy_buffer_;

        bool map_empty_{true};
        bool near_field_initialized_{false};
        void discardUpdateBatch();
        struct RaycastData {
            raycaster::RayCaster raycaster;
            std::queue<Vec3i> update_cache_id_g;
            std::vector<uint32_t> operation_cnt; // operation count for each point, used to determine whether the point is still in the cache
            std::vector<uint32_t> hit_cnt; // hit count for each point
            Vec3f cache_box_max{Vec3f::Zero()}, cache_box_min{Vec3f::Zero()};
            Vec3f local_update_box_max{Vec3f::Zero()}, local_update_box_min{Vec3f::Zero()}; // the bounding box of the update cache, used to determine whether a point is still in the cache
            int batch_update_counter{0};
            std::mutex raycast_range_mtx;
        } raycast_data_;

        vector<double> time_consuming_;
        vector<string> time_consuming_name_{"Total", "Raycast", "Update_cache", "Inflation", "PointCloudNumber",
                                            "CacheNumber", "InflationNumber"};

        // standardization query
        // Known free < l_free
        // occupied >= l_occ
        bool isKnownFree(const double &prob) const {
            return prob < cfg_.l_free;
        }

        bool isOccupied(const double &prob) const {
            return prob >= cfg_.l_occ;
        }

        bool isUnknown(const double &prob) const {
            return prob >= cfg_.l_free && prob < cfg_.l_occ;
        }

        void slideAllMap(const Vec3f &pos);

        // warning using this function will cause memory leak if the id_g is not in the map
        bool isOccupied(const Vec3i &id_g) const;

        bool isUnknown(const Vec3i &id_g) const;

        bool isKnownFree(const Vec3i &id_g) const;

        //====================================================================
        void resetCell(const int &hash_id) override;

        void probabilisticMapFromCache();

        void hitPointUpdate(const Vec3f &pos, const int &hash_id, const int &hit_num);

        void missPointUpdate(const Vec3f &pos, const int &hash_id, const int &hit_num);

        /// 过滤地图系点云并从雷达原点追踪射线，累计各体素本批次的 hit/miss。
        void raycastProcess(const PointCloud &input_cloud, const Vec3f &ray_origin);

        void insertUpdateCandidate(const Vec3i &id_g, bool is_hit);

        void updateLocalBox(const Vec3f &ray_origin);

        void resetLocalMap() override;

    private:
        // 固定超时 + 单调累计时长：续期只需把条目移到队尾，槽位索引支持立即删除。
        struct FadingEntry {
            int hash_id;
            long double deadline_ns;
        };
        using FadingQueue = std::list<FadingEntry>;
        FadingClock fading_clock_;
        std::optional<std::chrono::nanoseconds> fading_last_sample_;
        long double fading_elapsed_ns_{0};
        long double fading_timeout_ns_{0};
        FadingQueue fading_queue_;
        std::unordered_map<int, FadingQueue::iterator> fading_entries_;
        std::optional<Vec3f> esdf_tracking_position_;

        void sampleFadingClock();
        void refreshFading(int hash_id);
        void forgetFading(int hash_id);
    };
}
