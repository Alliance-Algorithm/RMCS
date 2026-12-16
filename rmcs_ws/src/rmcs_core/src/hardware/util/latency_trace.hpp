#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <format>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <span>
#include <sstream>
#include <stop_token>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

#include <librmcs/data/datas.hpp>

namespace rmcs_core::hardware::util {

struct EcatHostTraceRow {
    std::uint8_t cyclic_index = 0;
    std::uint8_t output_wkc = 0;
    std::uint8_t input_wkc = 0;
    std::uint8_t flags = 0;
    std::uint32_t tx_seq = 0;
    std::uint32_t rx_seq = 0;
    std::uint32_t rx_ack = 0;
    std::uint64_t tx_enqueue_ns = 0;
    std::uint64_t send_start_ns = 0;
    std::uint64_t output_recv_ns = 0;
    std::uint64_t input_recv_ns = 0;
    std::uint64_t dispatch_end_ns = 0;
};

struct BoardDiagTraceRow {
    std::uint64_t host_cb_ns = 0;
    std::uint8_t kind = 0;
    std::uint8_t bus = 0;
    std::uint16_t can_id = 0;
    std::uint32_t board_qus = 0;
    std::uint32_t aux0 = 0;
    std::uint32_t aux1 = 0;
    std::uint32_t aux2 = 0;
    std::uint32_t aux3 = 0;
};

struct ImuRxTraceRow {
    std::uint8_t is_gyro = 0;
    std::uint8_t ekf_updated = 0;
    std::uint32_t raw_board_qus = 0;
    std::int64_t lifted_board_qus = 0;
    std::uint64_t host_cb_enter_ns = 0;
    std::uint64_t host_ekf_done_ns = 0;
    std::int16_t x = 0;
    std::int16_t y = 0;
    std::int16_t z = 0;
};

struct CanHostRxTraceRow {
    std::uint64_t host_cb_ns = 0;
    std::uint8_t bus = 0;
    std::uint8_t dlc = 0;
    std::uint16_t can_id = 0;
    std::uint32_t data_lo = 0;
    std::uint32_t data_hi = 0;
};

struct ExecutorTickTraceRow {
    std::uint64_t tick = 0;
    std::uint64_t scheduled_ns = 0;
    std::uint64_t wheel_leg_update_ns = 0;
    std::uint64_t cmd_start_ns = 0;
    std::uint64_t cmd_end_ns = 0;
    std::uint64_t pd_applied_ns = 0;
    std::uint64_t pd_seq = 0;
    std::uint64_t rl_obs_seq = 0;
    std::uint64_t rl_action_seq = 0;
    std::uint64_t rl_obs_scheduled_ns = 0;
    std::uint64_t rl_submitted_ns = 0;
    std::uint64_t rl_infer_start_ns = 0;
    std::uint64_t rl_infer_end_ns = 0;
    std::uint64_t rl_published_ns = 0;
    std::uint64_t imu_last_rx_ns = 0;
    std::uint8_t control_enable = 0;
    std::int32_t excite_phase = 0;
    std::int32_t excite_axis = -1;
    double excite_cmd_nm = 0.;
    std::array<double, 6> cmd_torque{};
    std::array<double, 6> angle{};
    std::array<double, 6> velocity{};
    std::array<double, 6> torque{};
    std::array<std::uint64_t, 6> motor_rx_ns{};
    std::array<double, 3> gyro{};
    std::array<double, 3> gravity{};
};

template <typename T, std::size_t Capacity>
class AsyncTraceQueue {
    static_assert((Capacity & (Capacity - 1)) == 0, "Capacity must be a power of two");

public:
    bool try_push(const T& item) noexcept {
        const std::unique_lock lock{mutex_, std::try_to_lock};
        if (!lock.owns_lock()) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        const std::size_t next_head = (head_ + 1) & kMask;
        if (next_head == tail_) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }
        buffer_[head_] = item;
        head_ = next_head;
        return true;
    }

    std::size_t drain(std::vector<T>& out) {
        out.clear();
        const std::scoped_lock lock{mutex_};
        while (tail_ != head_) {
            out.push_back(buffer_[tail_]);
            tail_ = (tail_ + 1) & kMask;
        }
        return out.size();
    }

    std::uint64_t dropped() const noexcept { return dropped_.load(std::memory_order_relaxed); }

private:
    static constexpr std::size_t kMask = Capacity - 1;
    std::mutex mutex_;
    std::array<T, Capacity> buffer_{};
    std::size_t head_ = 0;
    std::size_t tail_ = 0;
    std::atomic<std::uint64_t> dropped_{0};
};

class LatencyTraceSink {
public:
    explicit LatencyTraceSink(std::string dir_template)
        : output_dir_(expand_timestamp(std::move(dir_template))) {
        std::filesystem::create_directories(output_dir_);
        ecat_host_file_.open(output_dir_ + "/ecat_host.csv", std::ios::out | std::ios::trunc);
        board_diag_file_.open(output_dir_ + "/board_diag.csv", std::ios::out | std::ios::trunc);
        imu_rx_file_.open(output_dir_ + "/imu_rx.csv", std::ios::out | std::ios::trunc);
        can_host_rx_file_.open(output_dir_ + "/can_host_rx.csv", std::ios::out | std::ios::trunc);
        executor_file_.open(output_dir_ + "/executor_1khz.csv", std::ios::out | std::ios::trunc);

        ecat_host_file_
            << "cyclic_index,output_wkc,input_wkc,flags,tx_seq,rx_seq,rx_ack,"
               "tx_enqueue_ns,send_start_ns,output_recv_ns,input_recv_ns,dispatch_end_ns\n";
        board_diag_file_ << "host_cb_ns,kind,bus,can_id,board_qus,aux0,aux1,aux2,aux3\n";
        imu_rx_file_
            << "is_gyro,ekf_updated,raw_board_qus,lifted_board_qus,"
               "host_cb_enter_ns,host_ekf_done_ns,x,y,z\n";
        can_host_rx_file_ << "host_cb_ns,bus,dlc,can_id,data_lo,data_hi\n";
        executor_file_
            << "tick,scheduled_ns,wheel_leg_update_ns,cmd_start_ns,cmd_end_ns,"
               "pd_applied_ns,pd_seq,rl_obs_seq,rl_action_seq,rl_obs_scheduled_ns,"
               "rl_submitted_ns,rl_infer_start_ns,rl_infer_end_ns,rl_published_ns,"
               "imu_last_rx_ns,control_enable,excite_phase,excite_axis,excite_cmd_nm,"
               "lh_cmd,lk_cmd,rh_cmd,rk_cmd,lw_cmd,rw_cmd,"
               "lh_q,lh_dq,lh_tau,lh_rx_ns,lk_q,lk_dq,lk_tau,lk_rx_ns,"
               "rh_q,rh_dq,rh_tau,rh_rx_ns,rk_q,rk_dq,rk_tau,rk_rx_ns,"
               "lw_q,lw_dq,lw_tau,lw_rx_ns,rw_q,rw_dq,rw_tau,rw_rx_ns,"
               "gyro_x,gyro_y,gyro_z,grav_x,grav_y,grav_z\n";
        executor_file_ << std::setprecision(9);

        writer_thread_ = std::jthread{[this](const std::stop_token& stop) { writer_loop(stop); }};
    }

    ~LatencyTraceSink() {
        if (writer_thread_.joinable()) {
            writer_thread_.request_stop();
            writer_thread_.join();
        }
        flush_all();
    }

    LatencyTraceSink(const LatencyTraceSink&) = delete;
    LatencyTraceSink& operator=(const LatencyTraceSink&) = delete;

    const std::string& output_dir() const noexcept { return output_dir_; }

    void push_ecat_host(const librmcs::data::EthercatHostDiagEvent& e) noexcept {
        ecat_host_queue_.try_push(EcatHostTraceRow{
            .cyclic_index = e.cyclic_index,
            .output_wkc = e.output_wkc,
            .input_wkc = e.input_wkc,
            .flags = e.flags,
            .tx_seq = e.tx_seq,
            .rx_seq = e.rx_seq,
            .rx_ack = e.rx_ack,
            .tx_enqueue_ns = e.tx_enqueue_ns,
            .send_start_ns = e.send_start_ns,
            .output_recv_ns = e.output_recv_ns,
            .input_recv_ns = e.input_recv_ns,
            .dispatch_end_ns = e.dispatch_end_ns,
        });
    }

    void push_board_diag(std::uint64_t host_cb_ns, const librmcs::data::LatencyDiagEventView& e) noexcept {
        board_diag_queue_.try_push(BoardDiagTraceRow{
            .host_cb_ns = host_cb_ns,
            .kind = static_cast<std::uint8_t>(e.kind),
            .bus = e.bus,
            .can_id = e.can_id,
            .board_qus = e.board_qus,
            .aux0 = e.aux0,
            .aux1 = e.aux1,
            .aux2 = e.aux2,
            .aux3 = e.aux3,
        });
    }

    void push_imu_rx(const ImuRxTraceRow& row) noexcept { imu_rx_queue_.try_push(row); }

    void push_can_host_rx(
        std::uint64_t host_cb_ns, std::uint8_t bus, std::uint32_t can_id,
        std::span<const std::byte> data) noexcept {
        std::uint8_t buf[8]{};
        const std::size_t n = std::min<std::size_t>(data.size(), 8);
        if (n > 0)
            std::memcpy(buf, data.data(), n);
        std::uint32_t lo = 0, hi = 0;
        std::memcpy(&lo, buf, 4);
        std::memcpy(&hi, buf + 4, 4);
        can_host_rx_queue_.try_push(CanHostRxTraceRow{
            .host_cb_ns = host_cb_ns,
            .bus = bus,
            .dlc = static_cast<std::uint8_t>(n),
            .can_id = static_cast<std::uint16_t>(can_id),
            .data_lo = lo,
            .data_hi = hi,
        });
    }

    void push_executor_tick(const ExecutorTickTraceRow& row) noexcept {
        executor_queue_.try_push(row);
    }

    std::string drop_summary() const {
        return std::format(
            "dir={} dropped(ecat={},board={},imu={},can={},exec={})", output_dir_,
            ecat_host_queue_.dropped(), board_diag_queue_.dropped(), imu_rx_queue_.dropped(),
            can_host_rx_queue_.dropped(), executor_queue_.dropped());
    }

private:
    static std::string expand_timestamp(std::string path) {
        constexpr std::string_view kPlaceholder = "<timestamp>";
        const auto pos = path.find(kPlaceholder);
        if (pos != std::string::npos) {
            const auto now = std::chrono::system_clock::now();
            const auto t = std::chrono::system_clock::to_time_t(now);
            std::tm local_tm{};
            localtime_r(&t, &local_tm);
            std::ostringstream ss;
            ss << std::put_time(&local_tm, "%Y-%m-%d_%H-%M-%S");
            path.replace(pos, kPlaceholder.size(), ss.str());
        }
        return path;
    }

    void writer_loop(const std::stop_token& stop) {
        std::vector<EcatHostTraceRow> ecat_batch;
        std::vector<BoardDiagTraceRow> board_batch;
        std::vector<ImuRxTraceRow> imu_batch;
        std::vector<CanHostRxTraceRow> can_batch;
        std::vector<ExecutorTickTraceRow> exec_batch;
        ecat_batch.reserve(1024);
        board_batch.reserve(4096);
        imu_batch.reserve(2048);
        can_batch.reserve(2048);
        exec_batch.reserve(512);

        std::size_t iter = 0;
        while (!stop.stop_requested()) {
            drain_once(ecat_batch, board_batch, imu_batch, can_batch, exec_batch);
            if (++iter % 20 == 0)
                flush_all();
            std::this_thread::sleep_for(std::chrono::milliseconds{25});
        }
        drain_once(ecat_batch, board_batch, imu_batch, can_batch, exec_batch);
        flush_all();
    }

    void drain_once(
        std::vector<EcatHostTraceRow>& ecat_batch, std::vector<BoardDiagTraceRow>& board_batch,
        std::vector<ImuRxTraceRow>& imu_batch, std::vector<CanHostRxTraceRow>& can_batch,
        std::vector<ExecutorTickTraceRow>& exec_batch) {
        if (ecat_host_queue_.drain(ecat_batch) > 0 && ecat_host_file_.is_open()) {
            for (const auto& r : ecat_batch) {
                ecat_host_file_ << static_cast<unsigned>(r.cyclic_index) << ','
                                << static_cast<unsigned>(r.output_wkc) << ','
                                << static_cast<unsigned>(r.input_wkc) << ','
                                << static_cast<unsigned>(r.flags) << ',' << r.tx_seq << ','
                                << r.rx_seq << ',' << r.rx_ack << ',' << r.tx_enqueue_ns << ','
                                << r.send_start_ns << ',' << r.output_recv_ns << ','
                                << r.input_recv_ns << ',' << r.dispatch_end_ns << '\n';
            }
        }
        if (board_diag_queue_.drain(board_batch) > 0 && board_diag_file_.is_open()) {
            for (const auto& r : board_batch) {
                board_diag_file_ << r.host_cb_ns << ',' << static_cast<unsigned>(r.kind) << ','
                                 << static_cast<unsigned>(r.bus) << ',' << r.can_id << ','
                                 << r.board_qus << ',' << r.aux0 << ',' << r.aux1 << ',' << r.aux2
                                 << ',' << r.aux3 << '\n';
            }
        }
        if (imu_rx_queue_.drain(imu_batch) > 0 && imu_rx_file_.is_open()) {
            for (const auto& r : imu_batch) {
                imu_rx_file_ << static_cast<unsigned>(r.is_gyro) << ','
                             << static_cast<unsigned>(r.ekf_updated) << ',' << r.raw_board_qus
                             << ',' << r.lifted_board_qus << ',' << r.host_cb_enter_ns << ','
                             << r.host_ekf_done_ns << ',' << r.x << ',' << r.y << ',' << r.z
                             << '\n';
            }
        }
        if (can_host_rx_queue_.drain(can_batch) > 0 && can_host_rx_file_.is_open()) {
            for (const auto& r : can_batch) {
                can_host_rx_file_ << r.host_cb_ns << ',' << static_cast<unsigned>(r.bus) << ','
                                  << static_cast<unsigned>(r.dlc) << ',' << r.can_id << ','
                                  << r.data_lo << ',' << r.data_hi << '\n';
            }
        }
        if (executor_queue_.drain(exec_batch) > 0 && executor_file_.is_open()) {
            for (const auto& r : exec_batch) {
                executor_file_ << r.tick << ',' << r.scheduled_ns << ',' << r.wheel_leg_update_ns
                               << ',' << r.cmd_start_ns << ',' << r.cmd_end_ns << ','
                               << r.pd_applied_ns << ',' << r.pd_seq << ',' << r.rl_obs_seq << ','
                               << r.rl_action_seq << ',' << r.rl_obs_scheduled_ns << ','
                               << r.rl_submitted_ns << ',' << r.rl_infer_start_ns << ','
                               << r.rl_infer_end_ns << ',' << r.rl_published_ns << ','
                               << r.imu_last_rx_ns << ',' << static_cast<unsigned>(r.control_enable)
                               << ',' << r.excite_phase << ',' << r.excite_axis << ','
                               << r.excite_cmd_nm;
                for (double c : r.cmd_torque)
                    executor_file_ << ',' << c;
                for (std::size_t i = 0; i < 6; ++i)
                    executor_file_ << ',' << r.angle[i] << ',' << r.velocity[i] << ','
                                   << r.torque[i] << ',' << r.motor_rx_ns[i];
                for (double g : r.gyro)
                    executor_file_ << ',' << g;
                for (double g : r.gravity)
                    executor_file_ << ',' << g;
                executor_file_ << '\n';
            }
        }
    }

    void flush_all() {
        if (ecat_host_file_.is_open())
            ecat_host_file_.flush();
        if (board_diag_file_.is_open())
            board_diag_file_.flush();
        if (imu_rx_file_.is_open())
            imu_rx_file_.flush();
        if (can_host_rx_file_.is_open())
            can_host_rx_file_.flush();
        if (executor_file_.is_open())
            executor_file_.flush();
    }

    std::string output_dir_;
    std::ofstream ecat_host_file_, board_diag_file_, imu_rx_file_, can_host_rx_file_,
        executor_file_;

    AsyncTraceQueue<EcatHostTraceRow, 16384> ecat_host_queue_;
    AsyncTraceQueue<BoardDiagTraceRow, 65536> board_diag_queue_;
    AsyncTraceQueue<ImuRxTraceRow, 32768> imu_rx_queue_;
    AsyncTraceQueue<CanHostRxTraceRow, 32768> can_host_rx_queue_;
    AsyncTraceQueue<ExecutorTickTraceRow, 8192> executor_queue_;

    std::jthread writer_thread_;
};

} // namespace rmcs_core::hardware::util
