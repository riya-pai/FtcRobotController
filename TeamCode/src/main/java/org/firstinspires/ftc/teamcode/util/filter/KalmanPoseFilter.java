package org.firstinspires.ftc.teamcode.util.filter;
import org.firstinspires.ftc.teamcode.pathing.util.Pose;

public class KalmanPoseFilter {

    // State vector and covariance (3x1, 3x3)
    private final double[] state = new double[3];   // [x, y, h]
    private double[][] P = new double[3][3];        // covariance matrix

    // Process and measurement covariances
    private double[][] Q = new double[3][3];
    private double[][] R = new double[3][3];

    private static final double INV_REG_EPS = 1e-9;

    public KalmanPoseFilter(Pose initial, double[][] initialP, double[][] initialQ, double[][] initialR) {
        validate3x3(initialP); validate3x3(initialQ); validate3x3(initialR);
        state[0] = initial.getX();
        state[1] = initial.getY();
        state[2] = normalizeAngle(initial.getH());
        P = copyMat(initialP);
        Q = copyMat(initialQ);
        R = copyMat(initialR);
    }

    /**
     * Predict step using an *absolute* predicted pose. This replaces the state with the
     * model prediction and increases covariance by Q (assuming F = I).
     *
     * NOTE: A more principled predict is to apply a motion model f(state, u) and propagate
     * P with the Jacobian F: P = F P F^T + Q. Use that if your motion model is not identity.
     */
    public void absolute(Pose modelPrediction) {
        validate3x3(P); validate3x3(Q);
        state[0] = modelPrediction.getX();
        state[1] = modelPrediction.getY();
        state[2] = normalizeAngle(modelPrediction.getH());
        P = add(P, Q);
        symmetrize(P);
    }

    /**
     * Update with measurement z (H = I).
     */
    public void sensor(Pose z) {
        validate3x3(P); validate3x3(R);
        double[] zVec = new double[] { z.getX(), z.getY(), z.getH() };

        // innovation y = z - x_pred, with heading normalized
        double[] innov = new double[3];
        innov[0] = zVec[0] - state[0];
        innov[1] = zVec[1] - state[1];
        innov[2] = normalizeAngle(zVec[2] - state[2]);

        // S = P + R
        double[][] S = add(P, R);
        double[][] S_inv = inverse3x3Regularized(S, INV_REG_EPS);

        // K = P * inv(S)
        double[][] K = multiply(P, S_inv);

        // state = state + K * innov
        double[] Kyi = multiply(K, innov);
        state[0] += Kyi[0];
        state[1] += Kyi[1];
        state[2] = normalizeAngle(state[2] + Kyi[2]);

        // Joseph form: P = (I-K) P (I-K)^T + K R K^T
        double[][] I = identity3();
        double[][] IminusK = subtract(I, K);
        double[][] term1 = multiply(multiply(IminusK, P), transpose(IminusK));
        double[][] KRKT = multiply(multiply(K, R), transpose(K));
        P = add(term1, KRKT);

        symmetrize(P);
    }

    // ----------------------
    // Getters / Setters
    // ----------------------
    public Pose getState() {
        return new Pose(state[0], state[1], state[2]);
    }

    public double[][] getCovariance() {
        return copyMat(P);
    }

    public void setQ(double[][] newQ) { validate3x3(newQ); Q = copyMat(newQ); }
    public void setR(double[][] newR) { validate3x3(newR); R = copyMat(newR); }
    public void setP(double[][] newP) { validate3x3(newP); P = copyMat(newP); }

    // ----------------------
    // 3x3 matrix helpers (same as your originals, plus transpose & validation)
    // ----------------------
    private static double[][] copyMat(double[][] a) {
        double[][] out = new double[3][3];
        for (int i = 0; i < 3; i++) System.arraycopy(a[i], 0, out[i], 0, 3);
        return out;
    }

    private static void validate3x3(double[][] a) {
        if (a == null || a.length != 3) throw new IllegalArgumentException("matrix must be 3x3");
        for (int i = 0; i < 3; i++) {
            if (a[i] == null || a[i].length != 3) throw new IllegalArgumentException("matrix must be 3x3");
        }
    }

    private static double[] multiply(double[][] A, double[] v) {
        double[] out = new double[3];
        for (int i = 0; i < 3; i++) out[i] = A[i][0] * v[0] + A[i][1] * v[1] + A[i][2] * v[2];
        return out;
    }

    private static double[][] multiply(double[][] A, double[][] B) {
        double[][] C = new double[3][3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                double s = 0.0;
                for (int k = 0; k < 3; k++) s += A[i][k] * B[k][j];
                C[i][j] = s;
            }
        }
        return C;
    }

    private static double[][] transpose(double[][] A) {
        double[][] T = new double[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) T[i][j] = A[j][i];
        return T;
    }

    private static double[][] add(double[][] A, double[][] B) {
        double[][] C = new double[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) C[i][j] = A[i][j] + B[i][j];
        return C;
    }

    private static double[][] subtract(double[][] A, double[][] B) {
        double[][] C = new double[3][3];
        for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) C[i][j] = A[i][j] - B[i][j];
        return C;
    }

    private static double[][] identity3() {
        double[][] I = new double[3][3];
        I[0][0] = 1; I[1][1] = 1; I[2][2] = 1;
        return I;
    }

    private static double[][] inverse3x3(double[][] m) {
        double a = m[0][0], b = m[0][1], c = m[0][2];
        double d = m[1][0], e = m[1][1], f = m[1][2];
        double g = m[2][0], h = m[2][1], i = m[2][2];
        double det = a * (e * i - f * h) - b * (d * i - f * g) + c * (d * h - e * g);
        if (Math.abs(det) < 1e-15) return null;
        double invDet = 1.0 / det;
        double[][] adj = new double[3][3];
        adj[0][0] =  (e * i - f * h);
        adj[1][0] = -(b * i - c * h);
        adj[2][0] =  (b * f - c * e);

        adj[0][1] = -(d * i - f * g);
        adj[1][1] =  (a * i - c * g);
        adj[2][1] = -(a * f - c * d);

        adj[0][2] =  (d * h - e * g);
        adj[1][2] = -(a * h - b * g);
        adj[2][2] =  (a * e - b * d);

        double[][] inv = new double[3][3];
        for (int r = 0; r < 3; r++) for (int c2 = 0; c2 < 3; c2++) inv[r][c2] = adj[r][c2] * invDet;
        return inv;
    }

    private static double[][] inverse3x3Regularized(double[][] m, double eps) {
        double[][] inv = inverse3x3(m);
        if (inv != null) return inv;
        double[][] pert = copyMat(m);
        pert[0][0] += eps; pert[1][1] += eps; pert[2][2] += eps;
        inv = inverse3x3(pert);
        if (inv != null) return inv;
        pert[0][0] += 1e-6; pert[1][1] += 1e-6; pert[2][2] += 1e-6;
        inv = inverse3x3(pert);
        if (inv != null) return inv;

        // Last-resort fallback: scaled identity based on trace to avoid returning null
        double trace = Math.abs(m[0][0]) + Math.abs(m[1][1]) + Math.abs(m[2][2]);
        double s = (trace > 0.0) ? (1.0 / trace) : 1.0;
        double[][] fallback = new double[3][3];
        fallback[0][0] = s; fallback[1][1] = s; fallback[2][2] = s;
        return fallback;
    }

    private static void symmetrize(double[][] M) {
        for (int r = 0; r < 3; r++) {
            for (int c = 0; c <= r; c++) {
                double avg = 0.5 * (M[r][c] + M[c][r]);
                M[r][c] = avg;
                M[c][r] = avg;
            }
        }
    }

    // ----------------------
    // Angle helpers
    // ----------------------
    private static double normalizeAngle(double a) {
        a = (a + Math.PI) % (2.0 * Math.PI);
        if (a < 0) a += 2.0 * Math.PI;
        return a - Math.PI;
    }
}

