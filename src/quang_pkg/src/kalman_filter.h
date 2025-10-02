#pragma once
#include <eigen3/Eigen/Geometry>

class AlphaBetaGamma2D {
public:
    AlphaBetaGamma2D(float dt) {
        this->dt = dt;

        // Hệ số lọc cố định
        alpha = 0.1f;
        beta  = 0.004f;
        gamma = 0.00005f;
        // beta  = 0.1f/50.0f; // Tỷ lệ beta so với alpha
        // gamma = 0.1f/2500.0f; // Tỷ lệ gamma so với alpha

        x.setZero();  // [x, y, vx, vy, ax, ay]
    }

    void predict() {
        float dt2 = 0.5f * dt * dt;

        // Dự đoán vị trí
        x(0) = x(0) + x(2) * dt + x(4) * dt2;
        x(1) = x(1) + x(3) * dt + x(5) * dt2;

        // Dự đoán vận tốc
        x(2) = x(2) + x(4) * dt;
        x(3) = x(3) + x(5) * dt;

        // Gia tốc giữ nguyên
        // x(4), x(5) không thay đổi
    }

    void update(const Eigen::Vector2f &z) {
        // Sai số đo vị trí
        Eigen::Vector2f residual;
        residual(0) = z(0) - x(0);
        residual(1) = z(1) - x(1);

        // Cập nhật theo hệ số alpha-beta-gamma
        x(0) = x(0) + alpha * residual(0);
        x(1) = x(1) + alpha * residual(1);

        x(2) = x(2) + (beta / dt) * residual(0);
        x(3) = x(3) + (beta / dt) * residual(1);

        x(4) = x(4) + (gamma / (dt * dt)) * residual(0);
        x(5) = x(5) + (gamma / (dt * dt)) * residual(1);
    }

    Eigen::Matrix<float, 6, 1> getState() const {
        return x;
    }

private:
    float dt;
    float alpha, beta, gamma;
    Eigen::Matrix<float, 6, 1> x;  // [x, y, vx, vy, ax, ay]
};
