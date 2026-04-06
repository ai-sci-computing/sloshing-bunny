/**
 * @file kernels.h
 * @brief SPH smoothing kernel functions for density estimation and pressure forces.
 *
 * All kernels are defined for 3D and parameterised by the smoothing radius h.
 * Header-only so that the compiler can inline them in the hot solver loops
 * (millions of evaluations per frame).
 *
 * References:
 *   - Poly6 / Spiky: Mueller et al., "Particle-Based Fluid Simulation for
 *     Interactive Applications", SCA 2003.
 *   - Cubic spline: Monaghan, "Smoothed Particle Hydrodynamics", Ann. Rev.
 *     Astron. Astrophys., 1992.
 *   - Tensile instability correction uses the Spiky kernel ratio; see
 *     Monaghan, "SPH without a Tensile Instability", J. Comp. Phys., 2000.
 */
#pragma once

#include <glm/glm.hpp>
#include <glm/gtc/constants.hpp>
#include <cmath>

namespace sloshing::kernels {

/**
 * @brief Poly6 smoothing kernel W(r, h) (Mueller et al. 2003).
 *
 * Used for density estimation because it is smooth and symmetric.
 * Defined as: W(r,h) = (315 / 64 pi h^9) * (h^2 - r^2)^3 for 0 <= r <= h.
 * Takes squared distance as input to avoid a sqrt in the inner loop.
 *
 * @param r2 Squared distance between particles |x_i - x_j|^2.
 * @param h  Smoothing radius (kernel support radius).
 * @return   Kernel value W(r, h), or 0 if r >= h.
 */
inline float poly6(float r2, float h) {
    if (r2 >= h * h) return 0.0f;
    float h2 = h * h;
    float diff = h2 - r2;
    float h9 = h2 * h2 * h2 * h2 * h; // h^9
    float coeff = 315.0f / (64.0f * glm::pi<float>() * h9);
    return coeff * diff * diff * diff;
}

/**
 * @brief Precomputed normalisation constant for the Spiky kernel gradient.
 *
 * Avoids recomputing -45/(pi*h^6) on every call (millions per frame).
 * Construct once per h value at the start of a substep and pass to
 * spiky_gradient(const glm::vec3&, const SpikyCoeff&).
 */
struct SpikyCoeff {
    float coeff; ///< Precomputed constant: -45 / (pi * h^6).
    float h;     ///< Smoothing radius this coefficient was computed for.

    /**
     * @brief Precompute the Spiky gradient normalisation constant.
     * @param h_ Smoothing radius.
     */
    explicit SpikyCoeff(float h_)
        : h(h_) {
        float h6 = h_ * h_ * h_ * h_ * h_ * h_;
        coeff = -45.0f / (glm::pi<float>() * h6);
    }
};

/**
 * @brief Gradient of the Spiky kernel using a precomputed coefficient.
 *
 * The Spiky kernel (Mueller et al. 2003) has a pointed shape that produces
 * non-zero repulsion even as r approaches 0, preventing particle clumping.
 * grad W_spiky(r, h) = coeff * (h - |r|)^2 * (r / |r|).
 *
 * @param r  Displacement vector from particle j to particle i (x_i - x_j).
 * @param sc Precomputed Spiky coefficient (contains h and the normalisation constant).
 * @return   Kernel gradient vector, or zero if |r| < epsilon or |r| >= h.
 */
inline glm::vec3 spiky_gradient(const glm::vec3& r, const SpikyCoeff& sc) {
    float r2 = glm::dot(r, r);
    if (r2 < 1e-16f || r2 >= sc.h * sc.h) return glm::vec3(0.0f);
    float r_len = std::sqrt(r2);
    float diff = sc.h - r_len;
    return sc.coeff * diff * diff * (r / r_len);
}

/**
 * @brief Gradient of the Spiky kernel (convenience overload, computes coefficient inline).
 *
 * Prefer the SpikyCoeff overload in tight loops to avoid redundant division.
 * grad W_spiky(r, h) = -(45 / pi h^6) * (h - |r|)^2 * (r / |r|).
 *
 * @param r Displacement vector x_i - x_j.
 * @param h Smoothing radius.
 * @return  Kernel gradient vector, or zero if |r| < epsilon or |r| >= h.
 */
inline glm::vec3 spiky_gradient(const glm::vec3& r, float h) {
    float r_len = glm::length(r);
    if (r_len < 1e-8f || r_len >= h) return glm::vec3(0.0f);
    float h6 = h * h * h * h * h * h;
    float coeff = -45.0f / (glm::pi<float>() * h6);
    float diff = h - r_len;
    return coeff * diff * diff * (r / r_len);
}

/**
 * @brief Spiky kernel scalar value W_spiky(r, h).
 *
 * W_spiky(r, h) = (15 / pi h^6) * (h - r)^3 for 0 <= r < h.
 * Used in the tensile instability correction (scorr) as the reference kernel value.
 *
 * @param r Distance between particles |x_i - x_j|.
 * @param h Smoothing radius.
 * @return  Kernel value, or 0 if r >= h or r < 0.
 */
inline float spiky(float r, float h) {
    if (r >= h || r < 0.0f) return 0.0f;
    float h6 = h * h * h * h * h * h;
    float coeff = 15.0f / (glm::pi<float>() * h6);
    float diff = h - r;
    return coeff * diff * diff * diff;
}

/**
 * @brief Cubic spline kernel W(r, h) -- Monaghan 1992.
 *
 * The standard SPH smoothing kernel with support radius 2h and C^2 continuity.
 * Normalised so that the integral over 3D space equals 1.
 *
 * q = r/h:
 *   W(q) = sigma * (1 - 1.5q^2 + 0.75q^3)    if 0 <= q <= 1
 *   W(q) = sigma * 0.25*(2-q)^3                if 1 <  q <= 2
 *   W(q) = 0                                   if q >  2
 * where sigma = 1/(pi * h^3) in 3D.
 *
 * @param r Distance between particles |x_i - x_j|.
 * @param h Smoothing radius (support extends to 2h).
 * @return  Kernel value W(r, h).
 */
inline float cubic_spline(float r, float h) {
    float q = r / h;
    if (q >= 2.0f) return 0.0f;
    float sigma = 1.0f / (glm::pi<float>() * h * h * h);
    if (q <= 1.0f) {
        return sigma * (1.0f - 1.5f * q * q + 0.75f * q * q * q);
    } else {
        float t = 2.0f - q;
        return sigma * 0.25f * t * t * t;
    }
}

/**
 * @brief Cubic spline kernel from squared distance (convenience wrapper).
 *
 * Computes sqrt(r2) internally; use when only r^2 is available.
 *
 * @param r2 Squared distance |x_i - x_j|^2.
 * @param h  Smoothing radius.
 * @return   Kernel value W(sqrt(r2), h).
 */
inline float cubic_spline_r2(float r2, float h) {
    return cubic_spline(std::sqrt(r2), h);
}

/**
 * @brief Gradient of the cubic spline kernel (Monaghan 1992, support = 2h).
 *
 * Returns grad_i W(x_i - x_j, h) = (dW/dr) * (x_i - x_j) / |x_i - x_j|.
 *
 * @param r_vec Displacement vector x_i - x_j.
 * @param h     Smoothing radius (support extends to 2h).
 * @return      Kernel gradient vector, or zero if |r| < epsilon or |r| >= 2h.
 */
inline glm::vec3 cubic_spline_gradient(const glm::vec3& r_vec, float h) {
    float r = glm::length(r_vec);
    if (r < 1e-8f || r >= 2.0f * h) return glm::vec3(0.0f);
    float q = r / h;
    float sigma = 1.0f / (glm::pi<float>() * h * h * h);
    float dWdq;
    if (q <= 1.0f) {
        dWdq = sigma * (-3.0f * q + 2.25f * q * q);
    } else {
        float t = 2.0f - q;
        dWdq = sigma * (-0.75f * t * t);
    }
    float dWdr = dWdq / h;  // dW/dr = (dW/dq) * (dq/dr) = (dW/dq) / h
    return dWdr * (r_vec / r);
}

/**
 * @brief Scalar radial derivative of the cubic spline kernel: dW/dr.
 *
 * Useful when the direction vector is handled separately (e.g., precomputed normalised direction).
 *
 * @param r Distance |x_i - x_j|.
 * @param h Smoothing radius (support extends to 2h).
 * @return  dW/dr at distance r, or 0 if r < epsilon or r >= 2h.
 */
inline float cubic_spline_derivative(float r, float h) {
    if (r < 1e-8f || r >= 2.0f * h) return 0.0f;
    float q = r / h;
    float sigma = 1.0f / (glm::pi<float>() * h * h * h);
    float dWdq;
    if (q <= 1.0f) {
        dWdq = sigma * (-3.0f * q + 2.25f * q * q);
    } else {
        float t = 2.0f - q;
        dWdq = sigma * (-0.75f * t * t);
    }
    return dWdq / h;
}

} // namespace sloshing::kernels
