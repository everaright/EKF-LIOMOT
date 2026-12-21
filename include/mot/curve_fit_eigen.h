#pragma once
// Lightweight cubic-polynomial least-squares fitter.
// Drop-in replacement for curve_fit_gtsam.h (which pulled in the whole GTSAM
// backend). Numerically equivalent: unweighted least squares of
//   a*t^3 + b*t^2 + c*t + d  over the samples, solved with Eigen QR.
#include <Eigen/Core>
#include <Eigen/Dense>
#include <vector>
#include <iostream>

class CurveFit
{
private:
    double abcd[4] = {0, 0, 0, 0}; // [a, b, c, d]
    double df = 0;                 // time origin

public:
    void Fitting(std::vector<double> t, std::vector<double> xy)
    {
        if (t.size() != xy.size() || t.empty())
        {
            std::cout << "CurveFit data error!" << std::endl;
            return;
        }
        df = t[0];
        const int n = static_cast<int>(t.size());
        Eigen::MatrixXd A(n, 4);
        Eigen::VectorXd y(n);
        for (int i = 0; i < n; ++i)
        {
            double tt = t[i] - df;
            A(i, 0) = tt * tt * tt;
            A(i, 1) = tt * tt;
            A(i, 2) = tt;
            A(i, 3) = 1.0;
            y(i) = xy[i];
        }
        // Unweighted least squares == the GTSAM version (all factors used the
        // same diagonal noise 1e-4, which is a uniform scalar weight).
        Eigen::Vector4d sol = A.colPivHouseholderQr().solve(y);
        for (int i = 0; i < 4; ++i) abcd[i] = sol(i);
    }

    double Predict(double t) const
    {
        double tt = t - df;
        return abcd[0] * tt * tt * tt + abcd[1] * tt * tt + abcd[2] * tt + abcd[3];
    }

    std::vector<double> GetParams() const
    {
        return std::vector<double>(abcd, abcd + 4);
    }
};
