# PX4 Otonom Rover Kod Örnekleri

Bu dokümanda PX4-Autopilot codebase'inde bulunan otonom rover kontrol örnekleri açıklanmaktadır.

## 1. Rover Position Control (`rover_pos_control`)

**Dosya:** `src/modules/rover_pos_control/RoverPositionControl.cpp`

### Otonom Waypoint Navigation

```cpp
// AUTONOMOUS FLIGHT - Waypoint'e gitme
if ((_control_mode.flag_control_auto_enabled ||
     _control_mode.flag_control_offboard_enabled) && pos_sp_triplet.current.valid) {

    _control_mode_current = UGV_POSCTRL_MODE_AUTO;

    // Current waypoint (hedef)
    matrix::Vector2d curr_wp(pos_sp_triplet.current.lat, pos_sp_triplet.current.lon);

    // Previous waypoint (başlangıç)
    matrix::Vector2d prev_wp = curr_wp;
    if (pos_sp_triplet.previous.valid) {
        prev_wp(0) = pos_sp_triplet.previous.lat;
        prev_wp(1) = pos_sp_triplet.previous.lon;
    }

    // Waypoint'e mesafe hesapla
    float dist_target = get_distance_to_next_waypoint(
        _global_pos.lat, _global_pos.lon,
        curr_wp(0), curr_wp(1)
    );

    switch (_pos_ctrl_state) {
    case GOTO_WAYPOINT:
        if (dist_target < _param_nav_loiter_rad.get()) {
            // Waypoint'e ulaşıldı, dur
            _pos_ctrl_state = STOPPING;
        } else {
            // Waypoint'e git
            Vector2f curr_pos_local{_local_pos.x, _local_pos.y};
            Vector2f curr_wp_local = _global_local_proj_ref.project(curr_wp(0), curr_wp(1));
            Vector2f prev_wp_local = _global_local_proj_ref.project(prev_wp(0), prev_wp(1));

            // Ground control ile navigate et
            _gnd_control.navigate_waypoints(
                prev_wp_local, curr_wp_local, curr_pos_local, ground_speed_2d
            );

            // Throttle kontrolü (hız kontrolü)
            _throttle_control = mission_throttle;

            // Yaw kontrolü (yön kontrolü)
            float desired_r = ground_speed_2d.norm_squared() /
                             math::abs_t(_gnd_control.nav_lateral_acceleration_demand());
            float desired_theta = (0.5f * M_PI_F) - atan2f(desired_r, _param_wheel_base.get());
            float control_effort = (desired_theta / _param_max_turn_angle.get()) *
                                  sign(_gnd_control.nav_lateral_acceleration_demand());
            control_effort = math::constrain(control_effort, -1.0f, 1.0f);
            _yaw_control = control_effort;
        }
        break;

    case STOPPING:
        _yaw_control = 0.0f;
        _throttle_control = 0.0f;

        // Yeni waypoint geldi mi kontrol et
        float dist_between_waypoints = get_distance_to_next_waypoint(
            _prev_wp(0), _prev_wp(1), curr_wp(0), curr_wp(1)
        );

        if (dist_between_waypoints > 0) {
            _pos_ctrl_state = GOTO_WAYPOINT; // Yeni waypoint'e git
        }
        break;
    }
}
```

### Hız Kontrolü (Closed Loop)

```cpp
if (_param_speed_control_mode.get() == 1) {
    // Closed loop hız kontrolü
    float mission_target_speed = _param_gndspeed_trim.get();

    if (PX4_ISFINITE(_pos_sp_triplet.current.cruising_speed) &&
        _pos_sp_triplet.current.cruising_speed > 0.1f) {
        mission_target_speed = _pos_sp_triplet.current.cruising_speed;
    }

    // Body frame'de hız
    const Dcmf R_to_body(Quatf(_vehicle_att.q).inversed());
    const Vector3f vel = R_to_body * Vector3f(ground_speed(0), ground_speed(1), ground_speed(2));
    const float x_vel = vel(0);
    const float x_acc = _vehicle_acceleration_sub.get().xyz[0];

    // PID ile throttle hesapla
    mission_throttle = _param_throttle_speed_scaler.get() *
                      pid_calculate(&_speed_ctrl, mission_target_speed, x_vel, x_acc, dt);

    // Throttle sınırla
    mission_throttle = math::constrain(mission_throttle,
                                      _param_throttle_min.get(),
                                      _param_throttle_max.get());
}
```

## 2. Navigator Mission (`navigator/mission.cpp`)

**Dosya:** `src/modules/navigator/mission.cpp`

### Mission Execution Flow

```cpp
void Mission::on_active()
{
    // Mission geçerliliğini kontrol et
    check_mission_valid(false);

    // Mission güncellemelerini kontrol et
    const bool mission_sub_updated = _mission_sub.updated();

    if (mission_sub_updated) {
        _navigator->reset_triplets();
        update_mission();
    }

    // Mission item'ları set et
    if (mission_sub_updated || _mission_waypoints_changed || _execution_mode_changed) {
        set_mission_items();
    }

    // Waypoint'e ulaşıldı mı kontrol et
    if (_mission_type != MISSION_TYPE_NONE && is_mission_item_reached_or_completed()) {
        set_mission_item_reached();

        if (_mission_item.autocontinue) {
            // Otomatik devam et
            advance_mission();
            set_mission_items();
        }
    }
}
```

### Waypoint'e Ulaşma Kontrolü

```cpp
bool Mission::is_mission_item_reached_or_completed()
{
    const hrt_abstime now = hrt_absolute_time();

    switch (_mission_item.nav_cmd) {
    case NAV_CMD_WAYPOINT:
        // Waypoint'e mesafe kontrolü
        float dist = get_distance_to_next_waypoint(
            _global_pos.lat, _global_pos.lon,
            _mission_item.lat, _mission_item.lon
        );

        // Acceptance radius içinde mi?
        if (dist < _mission_item.acceptance_radius) {
            return true;
        }
        break;

    case NAV_CMD_LOITER_TIME:
        // Loiter süresi doldu mu?
        if (_time_inside > get_time_inside(_mission_item)) {
            return true;
        }
        break;
    }

    return false;
}
```

## 3. Rover Lidar Guard (Senin Modülün)

**Dosya:** `src/modules/rover_lidar_guard/rover_lidar_guard.cpp`

### State Machine ile Otonom Kontrol

```cpp
void RoverLidarGuard::Run()
{
    // Lidar verilerini oku
    obstacle_distance_s obstacle_dist;
    if (_obstacle_distance_sub.update(&obstacle_dist)) {
        // 6 sektör analizi (180° FOV)
        analyze_obstacles(obstacle_dist);
    }

    // State machine
    switch (_current_state) {
    case STATE_DISABLED:
        // Motor kapalı
        set_motor_pwm(800); // Stop
        break;

    case STATE_DRIVE:
        // Normal sürüş
        if (has_obstacle_ahead()) {
            _current_state = STATE_BRAKE;
        } else {
            set_motor_pwm(_param_motor_speed.get());
        }
        break;

    case STATE_BRAKE:
        // Fren
        set_motor_pwm(800);
        if (obstacle_cleared()) {
            _current_state = STATE_AVOID;
        }
        break;

    case STATE_AVOID:
        // Engelden kaçın
        avoid_obstacle(); // Yön değiştir
        if (path_clear()) {
            _current_state = STATE_DRIVE;
        }
        break;
    }
}
```

## 4. Encoder Reader ile Otonom Odometry

**Senin encoder_reader modülün ile otonom kontrol örneği:**

```cpp
// encoder_reader'dan wheel_encoders topic'ini oku
wheel_encoders_s wheel_encoders;
if (_wheel_encoders_sub.update(&wheel_encoders)) {
    // Odometry hesapla
    float distance_left = wheel_encoders.distance_m[1];
    float distance_right = wheel_encoders.distance_m[0];

    // Differential drive odometry
    float wheel_base = 0.5f; // metre
    float distance_center = (distance_left + distance_right) / 2.0f;
    float delta_heading = (distance_right - distance_left) / wheel_base;

    // Pozisyon güncelle
    _odometry_x += distance_center * cosf(_odometry_yaw);
    _odometry_y += distance_center * sinf(_odometry_yaw);
    _odometry_yaw += delta_heading;

    // Waypoint'e mesafe hesapla
    float dx = target_waypoint_x - _odometry_x;
    float dy = target_waypoint_y - _odometry_y;
    float distance_to_waypoint = sqrtf(dx*dx + dy*dy);

    // Yön hesapla
    float desired_yaw = atan2f(dy, dx);
    float yaw_error = wrap_pi(desired_yaw - _odometry_yaw);

    // Motor kontrolü
    if (distance_to_waypoint > 0.5f) {
        // Waypoint'e git
        float base_speed = 0.3f; // m/s
        float turn_rate = yaw_error * 2.0f; // PID yerine basit P

        // Differential drive motor hızları
        float left_speed = base_speed - turn_rate * wheel_base / 2.0f;
        float right_speed = base_speed + turn_rate * wheel_base / 2.0f;

        // PWM'e çevir ve gönder
        set_motor_pwm_left(left_speed);
        set_motor_pwm_right(right_speed);
    } else {
        // Waypoint'e ulaşıldı
        stop_motors();
        advance_to_next_waypoint();
    }
}
```

## 5. Offboard Mode ile Otonom Kontrol

**MAVLink/ROS2 üzerinden setpoint gönderme:**

```cpp
// vehicle_local_position_setpoint topic'ine yaz
vehicle_local_position_setpoint_s setpoint{};
setpoint.timestamp = hrt_absolute_time();
setpoint.x = target_x;      // NED frame (North)
setpoint.y = target_y;      // NED frame (East)
setpoint.z = 0.0f;          // Down (rover için 0)
setpoint.vx = desired_vx;   // North velocity
setpoint.vy = desired_vy;   // East velocity
setpoint.yaw = desired_yaw; // Heading

_position_setpoint_pub.publish(setpoint);
```

## 6. Örnek Otonom Modül Yapısı

```cpp
class MyAutonomousModule : public ModuleBase<MyAutonomousModule>,
                          public ModuleParams,
                          public px4::ScheduledWorkItem {
public:
    MyAutonomousModule();
    ~MyAutonomousModule() override;

    static int task_spawn(int argc, char *argv[]);
    bool init() override;

private:
    void Run() override;

    // Subscriptions
    uORB::Subscription _wheel_encoders_sub{ORB_ID(wheel_encoders)};
    uORB::Subscription _vehicle_local_position_sub{ORB_ID(vehicle_local_position)};
    uORB::Subscription _position_setpoint_triplet_sub{ORB_ID(position_setpoint_triplet)};

    // Publications
    uORB::Publication<actuator_controls_s> _actuator_controls_pub{ORB_ID(actuator_controls_0)};

    // State
    float _odometry_x{0.0f};
    float _odometry_y{0.0f};
    float _odometry_yaw{0.0f};

    // Waypoints
    struct {
        float x;
        float y;
        float yaw;
    } _waypoints[10];
    int _current_waypoint_index{0};

    void update_odometry();
    void navigate_to_waypoint();
    void control_motors(float throttle, float steering);
};
```

## 7. Kullanışlı Fonksiyonlar

### Mesafe Hesaplama

```cpp
#include <lib/geo/geo.h>

float get_distance_to_next_waypoint(double lat_now, double lon_now,
                                    double lat_next, double lon_next)
{
    return get_distance_to_next_waypoint(lat_now, lon_now, lat_next, lon_next);
}
```

### Yaw Wrapping

```cpp
#include <matrix/math.hpp>
using matrix::wrap_pi;

float yaw_error = wrap_pi(desired_yaw - current_yaw);
```

### PID Controller

```cpp
#include <lib/pid/pid.h>

pid_init_t pid_params = {
    .kp = 1.0f,
    .ki = 0.0f,
    .kd = 0.0f,
    .limit = 1.0f
};
pid_t pid;
pid_init(&pid, PID_MODE_DERIVATIV_NONE, 0.01f);
pid_set_parameters(&pid, &pid_params);

float output = pid_calculate(&pid, setpoint, current_value, 0.0f, dt);
```

## 8. Test ve Debug

```cpp
// Status print
PX4_INFO("Odometry: x=%.2f, y=%.2f, yaw=%.1f deg",
         _odometry_x, _odometry_y, _odometry_yaw * 180.0f / M_PI_F);
PX4_INFO("Waypoint %d: dist=%.2f m, yaw_error=%.1f deg",
         _current_waypoint_index, distance_to_waypoint, yaw_error * 180.0f / M_PI_F);
```

## Özet

1. **Rover Position Control**: Waypoint navigation, hız kontrolü, yön kontrolü
2. **Navigator Mission**: Mission execution, waypoint takibi, otomatik ilerleme
3. **Rover Lidar Guard**: State machine ile engel kaçınma
4. **Encoder Reader**: Odometry için wheel encoder verisi
5. **Offboard Mode**: External setpoint gönderme

Bu örnekleri kullanarak kendi otonom modülünü yazabilirsin!






