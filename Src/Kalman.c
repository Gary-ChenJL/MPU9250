/**
 * @file Kalman.c
 * @brief Kalman filter implementation for sensor fusion
 *
 * This implementation uses a 2-state Kalman filter to estimate tilt angles
 * by fusing accelerometer and gyroscope data.
 *
 * State vector:
 *   x = [angle, bias]'
 *
 * Process model:
 *   angle(k+1) = angle(k) + dt * (gyro_rate - bias(k))
 *   bias(k+1) = bias(k)
 *
 * Measurement model:
 *   z = angle (from accelerometer)
 *
 * @author Claude AI
 * @date 2025-11-05
 */

#include "Kalman.h"

/**
 * @brief Initialize Kalman filter with default parameters
 */
void Kalman_Init(Kalman_t *kalman) {
    /* Default tuning parameters */
    kalman->Q_angle = 0.001;     // Process noise variance for angle
    kalman->Q_bias = 0.003;      // Process noise variance for gyroscope bias
    kalman->R_measure = 0.03;    // Measurement noise variance

    /* Initialize state */
    kalman->angle = 0.0;         // Reset angle
    kalman->bias = 0.0;          // Reset bias
    kalman->rate = 0.0;          // Reset rate

    /* Initialize error covariance matrix P */
    kalman->P[0][0] = 0.0;       // P(0,0)
    kalman->P[0][1] = 0.0;       // P(0,1)
    kalman->P[1][0] = 0.0;       // P(1,0)
    kalman->P[1][1] = 0.0;       // P(1,1)
}

/**
 * @brief Set initial angle
 */
void Kalman_SetAngle(Kalman_t *kalman, double angle) {
    kalman->angle = angle;
}

/**
 * @brief Get the current estimated angle
 */
double Kalman_GetAngle(Kalman_t *kalman) {
    return kalman->angle;
}

/**
 * @brief Set Q_angle parameter
 */
void Kalman_SetQangle(Kalman_t *kalman, double Q_angle) {
    kalman->Q_angle = Q_angle;
}

/**
 * @brief Set Q_bias parameter
 */
void Kalman_SetQbias(Kalman_t *kalman, double Q_bias) {
    kalman->Q_bias = Q_bias;
}

/**
 * @brief Set R_measure parameter
 */
void Kalman_SetRmeasure(Kalman_t *kalman, double R_measure) {
    kalman->R_measure = R_measure;
}

/**
 * @brief Kalman filter update step
 *
 * This function implements the standard Kalman filter algorithm:
 *
 * Prediction step:
 *   1. Predict state: x̂(k|k-1) = A * x̂(k-1|k-1) + B * u(k)
 *   2. Predict covariance: P(k|k-1) = A * P(k-1|k-1) * A' + Q
 *
 * Update step:
 *   3. Innovation: y(k) = z(k) - H * x̂(k|k-1)
 *   4. Innovation covariance: S(k) = H * P(k|k-1) * H' + R
 *   5. Kalman gain: K(k) = P(k|k-1) * H' * inv(S(k))
 *   6. Update state: x̂(k|k) = x̂(k|k-1) + K(k) * y(k)
 *   7. Update covariance: P(k|k) = (I - K(k) * H) * P(k|k-1)
 *
 * @param kalman Pointer to Kalman filter structure
 * @param newAngle Angle from accelerometer (degrees)
 * @param newRate Angular rate from gyroscope (degrees/second)
 * @param dt Time step (seconds)
 * @return Filtered angle estimate (degrees)
 */
double Kalman_GetAngle_Update(Kalman_t *kalman, double newAngle, double newRate, double dt) {
    /* Step 1: Predict state
     * angle(k|k-1) = angle(k-1) + dt * (newRate - bias(k-1))
     * bias(k|k-1) = bias(k-1)
     */
    kalman->rate = newRate - kalman->bias;
    kalman->angle += dt * kalman->rate;

    /* Step 2: Predict error covariance
     * P(k|k-1) = A * P(k-1) * A' + Q
     *
     * Where A = [1  -dt]
     *           [0   1 ]
     *
     * P = [P00  P01]
     *     [P10  P11]
     */
    kalman->P[0][0] += dt * (dt * kalman->P[1][1] - kalman->P[0][1] - kalman->P[1][0] + kalman->Q_angle);
    kalman->P[0][1] -= dt * kalman->P[1][1];
    kalman->P[1][0] -= dt * kalman->P[1][1];
    kalman->P[1][1] += kalman->Q_bias * dt;

    /* Step 3: Innovation (measurement residual)
     * y = z - H * x̂(k|k-1)
     * where H = [1  0], z = newAngle
     */
    double y = newAngle - kalman->angle;

    /* Step 4: Innovation covariance
     * S = H * P(k|k-1) * H' + R
     * S = P[0][0] + R_measure
     */
    double S = kalman->P[0][0] + kalman->R_measure;

    /* Step 5: Kalman gain
     * K = P(k|k-1) * H' * inv(S)
     * K = [P[0][0] / S]
     *     [P[1][0] / S]
     */
    double K[2];
    K[0] = kalman->P[0][0] / S;
    K[1] = kalman->P[1][0] / S;

    /* Step 6: Update state estimate
     * x̂(k|k) = x̂(k|k-1) + K * y
     */
    kalman->angle += K[0] * y;
    kalman->bias += K[1] * y;

    /* Step 7: Update error covariance
     * P(k|k) = (I - K * H) * P(k|k-1)
     * P(k|k) = P(k|k-1) - K * S * K'
     */
    double P00_temp = kalman->P[0][0];
    double P01_temp = kalman->P[0][1];

    kalman->P[0][0] -= K[0] * P00_temp;
    kalman->P[0][1] -= K[0] * P01_temp;
    kalman->P[1][0] -= K[1] * P00_temp;
    kalman->P[1][1] -= K[1] * P01_temp;

    return kalman->angle;
}
