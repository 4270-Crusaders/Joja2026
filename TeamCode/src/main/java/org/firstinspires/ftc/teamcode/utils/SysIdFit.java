package org.firstinspires.ftc.teamcode.utils;

import java.util.ArrayList;
import java.util.List;

/**
 * WPILib-style system identification for a simple motor (2026-12-12). Plain Java, so it can be checked off the robot.
 *
 * Same method as WPILib SysId (docs.wpilib.org > Advanced Controls > System Identification):
 *   1. Record volts and speed during 4 kinds of test: quasistatic (slow voltage ramp, acceleration ~0) and
 *      dynamic (voltage step, big acceleration), forward and reverse. Each test is one "segment".
 *   1b. FTC addition: the hub's measured speed is LATE (it's averaged over a short window), so each speed sample
 *      is paired with the volts from measurementDelay seconds earlier. Without this, kA comes out far too small.
 *   2. Speed and acceleration from a local least squares fit (a parabola through EVERY sample within +/- the
 *      window, Savitzky-Golay style, never across two tests). 2026-12-13: was a 2-point difference, which threw
 *      away all the samples in between and let encoder tick noise into kA.
 *   3. Drop samples slower than the motion threshold (the motor isn't really moving there yet).
 *   4. One ordinary least squares fit of all samples together:  V = kS * sign(v) + kV * v + kA * a
 *   5. Feedback gain kP from an LQR on that model (like WPILib's "Feedback Analysis"), with the velocity
 *      measurement delay taken into account.
 *
 * Units are whatever you give it: here volts, RPM and RPM per second.
 */
public final class SysIdFit {

    /** The fit: gains in volts, plus how well the model fits the data. */
    public static final class Result {
        public double kS, kV, kA;   // volts, volts per unit, volts per unit/s
        public double r2;           // 1.0 = the model explains all the data
        public double rmse;         // typical volts the model is off by
        public int samples;         // samples used (after the motion threshold)
        public boolean ok;
        public String problem = "";
    }

    private final List<double[]> rows = new ArrayList<>(); // {segment, t, volts, velocity}

    /** Adds one sample. segment = which test it came from (acceleration is never taken across two). */
    public void add(int segment, double tSeconds, double volts, double velocity) {
        rows.add(new double[]{segment, tSeconds, volts, velocity});
    }

    public int size() { return rows.size(); }

    public void clear() { rows.clear(); }

    /** Every sample, {segment, t, volts, velocity}, e.g. to save as a CSV. */
    public List<double[]> rows() { return rows; }

    /**
     * Fits V = kS * sign(v) + kV * v + kA * a.
     * @param motionThreshold samples slower than this are left out (WPILib's "Velocity Threshold")
     * @param halfWindow      acceleration = speed change over +/- this many samples
     */
    public Result fit(double motionThreshold, int halfWindow) { return fit(motionThreshold, halfWindow, 0.0); }

    /** Same, pairing each speed with the volts measurementDelay seconds earlier (see 1b above). */
    public Result fit(double motionThreshold, int halfWindow, double measurementDelay) {
        return fit(motionThreshold, halfWindow, measurementDelay, Integer.MIN_VALUE, Integer.MAX_VALUE);
    }

    /** Same, using only the tests (segments) from segFrom to segTo, e.g. one run of a repeated test. */
    public Result fit(double motionThreshold, int halfWindow, double measurementDelay, int segFrom, int segTo) {
        Result res = new Result();
        double[][] xtx = new double[3][3];
        double[] xty = new double[3];
        double sumY = 0, sumYY = 0;
        int n = 0;
        double[] va = new double[2];
        for (int i = halfWindow; i < rows.size() - halfWindow; i++) {
            double[] lo = rows.get(i - halfWindow), mid = rows.get(i), hi = rows.get(i + halfWindow);
            if (mid[0] < segFrom || mid[0] > segTo) continue;
            if (lo[0] != mid[0] || hi[0] != mid[0]) continue; // window crosses into another test
            double volts = voltsAt(i, mid[1] - measurementDelay);
            if (Double.isNaN(volts) || Math.abs(mid[3]) < motionThreshold || volts == 0) continue;
            if (!localFit(i, halfWindow, va)) continue;
            double v = va[0], a = va[1];
            if (Math.abs(v) < motionThreshold) continue;
            if (!isFinite(v) || !isFinite(a) || !isFinite(volts)) continue;
            double[] x = {Math.signum(v), v, a};
            for (int r = 0; r < 3; r++) {
                for (int c = 0; c < 3; c++) xtx[r][c] += x[r] * x[c];
                xty[r] += x[r] * volts;
            }
            sumY += volts;
            sumYY += volts * volts;
            n++;
        }
        res.samples = n;
        if (n < 20) {
            res.problem = "only " + n + " samples above the motion threshold";
            return res;
        }
        double[] k = solve3(xtx, xty);
        if (k == null) {
            res.problem = "the data can't separate kS / kV / kA (did the dynamic test run?)";
            return res;
        }
        res.kS = k[0];
        res.kV = k[1];
        res.kA = k[2];
        // Residuals: sum (y - x.k)^2 = yy - 2 k.xty + k.xtx.k
        double ssRes = sumYY - 2 * dot(k, xty) + dot(k, mul(xtx, k));
        double ssTot = sumYY - sumY * sumY / n;
        res.r2 = ssTot > 0 ? 1.0 - ssRes / ssTot : 0.0;
        res.rmse = Math.sqrt(Math.max(0.0, ssRes) / n);
        res.ok = res.kV > 0 && res.kA > 0;
        if (!res.ok) res.problem = "kV or kA came out <= 0 (noisy data? raise the motion threshold)";
        return res;
    }

    /**
     * Velocity kP (volts per unit of error) from an LQR on dv/dt = (-kV v + V) / kA, like WPILib's feedback
     * analysis: the loop may be off by maxError at most, using at most maxVolts of feedback to fix it.
     * @param loopSeconds the control loop period
     * @param delaySeconds how late the measured speed is (encoder velocity window + loop)
     */
    public static double lqrVelocityKp(double kV, double kA, double maxError, double maxVolts,
                                       double loopSeconds, double delaySeconds) {
        if (kV <= 0 || kA <= 0 || loopSeconds <= 0) return 0.0;
        double cA = -kV / kA, cB = 1.0 / kA;
        double a = Math.exp(cA * loopSeconds);        // discrete plant: v[k+1] = a v[k] + b u[k]
        double b = (a - 1.0) / cA * cB;
        double q = 1.0 / (maxError * maxError), r = 1.0 / (maxVolts * maxVolts);
        double p = q;
        for (int i = 0; i < 10000; i++) {             // scalar discrete Riccati equation
            double next = q + a * a * p - (a * b * p) * (a * b * p) / (r + b * b * p);
            if (Math.abs(next - p) <= 1e-12 * Math.max(1.0, p)) { p = next; break; }
            p = next;
        }
        double kP = a * b * p / (r + b * b * p);
        // Delay compensation (WPILib LinearQuadraticRegulator.latencyCompensate): K (A - B K)^(delay / dt)
        if (delaySeconds > 0) kP *= Math.pow(Math.max(0.0, a - b * kP), delaySeconds / loopSeconds);
        return kP;
    }

    /**
     * Speed and acceleration at row i from a least squares parabola v(t) = c0 + c1 (t - ti) + c2 (t - ti)^2 through
     * all rows i-half .. i+half (same test, checked by the caller). out = {c0 smoothed speed, c1 acceleration}.
     * Uses the real sample times, so an uneven loop doesn't matter.
     */
    private boolean localFit(int i, int half, double[] out) {
        double ti = rows.get(i)[1];
        double[][] m = new double[3][3];
        double[] y = new double[3];
        for (int j = i - half; j <= i + half; j++) {
            double[] r = rows.get(j);
            double d = r[1] - ti, v = r[3];
            if (!isFinite(v)) return false;
            double[] x = {1.0, d, d * d};
            for (int p = 0; p < 3; p++) {
                for (int q = 0; q < 3; q++) m[p][q] += x[p] * x[q];
                y[p] += x[p] * v;
            }
        }
        double[] c = solve3(m, y);
        if (c == null) return false;
        out[0] = c[0];
        out[1] = c[1];
        return true;
    }

    /** The volts applied at time t, in the same test as row i (NaN = before that test started). */
    private double voltsAt(int i, double t) {
        double seg = rows.get(i)[0];
        int j = i;
        while (j > 0 && rows.get(j)[1] > t && rows.get(j - 1)[0] == seg) j--;
        return rows.get(j)[1] <= t + 1e-9 ? rows.get(j)[2] : Double.NaN;
    }

    private static boolean isFinite(double x) { return !Double.isNaN(x) && !Double.isInfinite(x); }

    // ---- small linear algebra ----

    private static double dot(double[] a, double[] b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

    private static double[] mul(double[][] m, double[] v) {
        return new double[]{dot(m[0], v), dot(m[1], v), dot(m[2], v)};
    }

    /** Solves m x = y (3x3) by Gaussian elimination with pivoting. null = singular. */
    private static double[] solve3(double[][] m0, double[] y0) {
        double[][] m = new double[3][4];
        double scale = 0;
        for (int r = 0; r < 3; r++) {
            System.arraycopy(m0[r], 0, m[r], 0, 3);
            m[r][3] = y0[r];
            for (int c = 0; c < 3; c++) scale = Math.max(scale, Math.abs(m0[r][c]));
        }
        for (int c = 0; c < 3; c++) {
            int piv = c;
            for (int r = c + 1; r < 3; r++) if (Math.abs(m[r][c]) > Math.abs(m[piv][c])) piv = r;
            if (Math.abs(m[piv][c]) <= 1e-12 * Math.max(1.0, scale)) return null;
            double[] t = m[c]; m[c] = m[piv]; m[piv] = t;
            for (int r = 0; r < 3; r++) {
                if (r == c) continue;
                double f = m[r][c] / m[c][c];
                for (int k = c; k < 4; k++) m[r][k] -= f * m[c][k];
            }
        }
        return new double[]{m[0][3] / m[0][0], m[1][3] / m[1][1], m[2][3] / m[2][2]};
    }
}
