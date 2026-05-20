#pragma once

#include <Eigen/Dense>

namespace usv {

// Hardcoded extrinsics copied from D:/BerthDetectionCPP/main.cpp.
// Provides transforms from each lidar's local frame into lidar 210 frame.
//
// Index mapping matches MainWindow lidar_configs:
// 0: 210, 1: 211, 2: 201, 3: 213, 4: 214
class LidarExtrinsics210 {
public:
    static Eigen::Matrix4d T_Lidar_To_210(int index) {
        switch (index) {
        case 0: return Eigen::Matrix4d::Identity();
        case 1: return T_211_TO_210();
        case 2: return T_201_TO_210();
        case 3: return T_213_TO_210();
        case 4: return T_214_TO_210();
        default: return Eigen::Matrix4d::Identity();
        }
    }

private:
    static Eigen::Matrix4d CALIB_210_TO_IMU() {
        Eigen::Matrix4d m;
        m << 0.2387238631, 0.9710796024, 0.0039156429, 3.6351670560,
             0.9710397881, -0.2386702246, -0.0108745508, 0.4236419816,
             -0.0096254979, 0.0063982599, -0.9999332016, -1.2513992524,
             0.0, 0.0, 0.0, 1.0;
        return m;
    }

    static Eigen::Matrix4d CALIB_211_TO_IMU() {
        Eigen::Matrix4d m;
        m << -0.5260624350, 0.8504439720, 0.0018343261, 3.5200000000,
             0.8502844800, 0.5259193010, 0.0206201755, 0.7050000000,
             0.0165715965, 0.0124071987, -0.9997856990, -1.3040000000,
             0.0, 0.0, 0.0, 1.0;
        return m;
    }

    static Eigen::Matrix4d CALIB_213_TO_IMU() {
        Eigen::Matrix4d m;
        m << -0.1565740974, 0.9805283814, 0.1185269811, 2.7546234578,
             0.9765543576, 0.1716445771, -0.1299219989, -0.5930055044,
             -0.1477367208, 0.0954056202, -0.9844143584, -0.8966795194,
             0.0, 0.0, 0.0, 1.0;
        return m;
    }

    static Eigen::Matrix4d CALIB_214_TO_IMU() {
        Eigen::Matrix4d m;
        m << 0.1125405083, -0.9889026136, 0.0969858485, 2.7196879889,
             -0.9843948977, -0.0976714554, 0.1463795481, 1.6107702982,
             -0.1352823687, -0.1119460032, -0.9844626824, -0.8665414428,
             0.0, 0.0, 0.0, 1.0;
        return m;
    }

    static Eigen::Matrix4d CALIB_201_TO_IMU() {
        Eigen::Matrix4d m;
        m << -0.9981000973, -0.0573027504, 0.0226404626, -7.9772689902,
             -0.0570850165, 0.9983177285, 0.0101495763, -0.3102682585,
             -0.0231839739, 0.0088378619, -0.9996921504, -1.3787510272,
             0.0, 0.0, 0.0, 1.0;
        return m;
    }

    static Eigen::Matrix4d inv_210() {
        return CALIB_210_TO_IMU().inverse();
    }

    static Eigen::Matrix4d T_211_TO_210() { return inv_210() * CALIB_211_TO_IMU(); }
    static Eigen::Matrix4d T_213_TO_210() { return inv_210() * CALIB_213_TO_IMU(); }
    static Eigen::Matrix4d T_214_TO_210() { return inv_210() * CALIB_214_TO_IMU(); }
    static Eigen::Matrix4d T_201_TO_210() { return inv_210() * CALIB_201_TO_IMU(); }
};

} // namespace usv

