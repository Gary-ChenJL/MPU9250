/**
 * @file Kalman.h
 * @brief Kalman filter for sensor fusion (accelerometer + gyroscope)
 *
 * This implementation is based on the work by Kristian Lauszus (TKJ Electronics)
 * Used for fusing accelerometer and gyroscope data to estimate tilt angles
 * with reduced noise and drift.
 *
 * @author Claude AI
 * @date 2025-11-05
 */

#ifndef KALMAN_H_
#define KALMAN_H_

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Kalman filter structure
 *
 * State vector: [angle, bias]
 * - angle: estimated angle (roll or pitch)
 * - bias: estimated gyroscope bias
 */
typedef struct {
    /* Kalman filter variables */
    double Q_angle;      // Process noise variance for the accelerometer
    double Q_bias;       // Process noise variance for the gyroscope bias
    double R_measure;    // Measurement noise variance (accelerometer)

    double angle;        // The estimated angle (output)
    double bias;         // The estimated gyroscope bias
    double rate;         // The unbiased rate calculated from the gyroscope

    /* Error covariance matrix P */
    double P[2][2];      // 2x2 error covariance matrix
} Kalman_t;

/**
 * @brief Initialize Kalman filter with default parameters
 *
 * Default tuning parameters:
 * - Q_angle = 0.001 (process noise for angle)
 * - Q_bias = 0.003 (process noise for bias)
 * - R_measure = 0.03 (measurement noise)
 *
 * @param kalman Pointer to Kalman filter structure
 */
void Kalman_Init(Kalman_t *kalman);

/**
 * @brief Set initial angle for the Kalman filter
 *
 * @param kalman Pointer to Kalman filter structure
 * @param angle Initial angle in degrees
 */
void Kalman_SetAngle(Kalman_t *kalman, double angle);

/**
 * @brief Get the current estimated angle
 *
 * @param kalman Pointer to Kalman filter structure
 * @return Current estimated angle in degrees
 */
double Kalman_GetAngle(Kalman_t *kalman);

/**
 * @brief Set Q_angle (process noise variance for angle)
 *
 * @param kalman Pointer to Kalman filter structure
 * @param Q_angle Process noise variance
 */
void Kalman_SetQangle(Kalman_t *kalman, double Q_angle);

/**
 * @brief Set Q_bias (process noise variance for gyroscope bias)
 *
 * @param kalman Pointer to Kalman filter structure
 * @param Q_bias Process noise variance for bias
 */
void Kalman_SetQbias(Kalman_t *kalman, double Q_bias);

/**
 * @brief Set R_measure (measurement noise variance)
 *
 * @param kalman Pointer to Kalman filter structure
 * @param R_measure Measurement noise variance
 */
void Kalman_SetRmeasure(Kalman_t *kalman, double R_measure);

/**
 * @brief Update Kalman filter with new measurements
 *
 * This is the main Kalman filter algorithm that performs:
 * 1. Prediction step using gyroscope data
 * 2. Update step using accelerometer data
 *
 * @param kalman Pointer to Kalman filter structure
 * @param newAngle Angle measured from accelerometer (degrees)
 * @param newRate Angular rate from gyroscope (degrees/second)
 * @param dt Time step since last update (seconds)
 * @return Filtered angle estimate in degrees
 */
double Kalman_GetAngle_Update(Kalman_t *kalman, double newAngle, double newRate, double dt);

#ifdef __cplusplus
}
#endif

#endif /* KALMAN_H_ */
