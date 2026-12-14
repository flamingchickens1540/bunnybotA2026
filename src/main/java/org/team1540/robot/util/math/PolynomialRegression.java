package org.team1540.robot.util.math;

import Jama.Matrix;
import Jama.QRDecomposition;

// NOTE: This file is available at
// http://algs4.cs.princeton.edu/14analysis/PolynomialRegression.java.html

/** Least-squares polynomial fit, from Princeton's algs4. Used by feedforward characterization. */
public class PolynomialRegression implements Comparable<PolynomialRegression> {
    private final String variableName;
    private int degree;
    private final Matrix beta;
    private final double sse;
    private double sst;

    public PolynomialRegression(double[] x, double[] y, int degree) {
        this(x, y, degree, "n");
    }

    public PolynomialRegression(double[] x, double[] y, int degree, String variableName) {
        this.degree = degree;
        this.variableName = variableName;

        int n = x.length;
        QRDecomposition qr = null;
        Matrix matrixX = null;

        while (true) {
            double[][] vandermonde = new double[n][this.degree + 1];
            for (int i = 0; i < n; i++) {
                for (int j = 0; j <= this.degree; j++) {
                    vandermonde[i][j] = Math.pow(x[i], j);
                }
            }
            matrixX = new Matrix(vandermonde);

            qr = new QRDecomposition(matrixX);
            if (qr.isFullRank()) break;

            this.degree--;
        }

        Matrix matrixY = new Matrix(y, n);

        beta = qr.solve(matrixY);

        double sum = 0.0;
        for (int i = 0; i < n; i++) sum += y[i];
        double mean = sum / n;

        for (int i = 0; i < n; i++) {
            double dev = y[i] - mean;
            sst += dev * dev;
        }

        Matrix residuals = matrixX.times(beta).minus(matrixY);
        sse = residuals.norm2() * residuals.norm2();
    }

    public double beta(int j) {
        if (Math.abs(beta.get(j, 0)) < 1E-4) return 0.0;
        return beta.get(j, 0);
    }

    public int degree() {
        return degree;
    }

    public double R2() {
        if (sst == 0.0) return 1.0;
        return 1.0 - sse / sst;
    }

    public double predict(double x) {
        double y = 0.0;
        for (int j = degree; j >= 0; j--) y = beta(j) + (x * y);
        return y;
    }

    public String toString() {
        StringBuilder s = new StringBuilder();
        int j = degree;

        while (j >= 0 && Math.abs(beta(j)) < 1E-5) j--;

        while (j >= 0) {
            if (j == 0) s.append(String.format("%.10f ", beta(j)));
            else if (j == 1) s.append(String.format("%.10f %s + ", beta(j), variableName));
            else s.append(String.format("%.10f %s^%d + ", beta(j), variableName, j));
            j--;
        }
        s = s.append("  (R^2 = " + String.format("%.3f", R2()) + ")");

        return s.toString().replace("+ -", "- ");
    }

    public int compareTo(PolynomialRegression that) {
        double EPSILON = 1E-5;
        int maxDegree = Math.max(this.degree(), that.degree());
        for (int j = maxDegree; j >= 0; j--) {
            double term1 = 0.0;
            double term2 = 0.0;
            if (this.degree() >= j) term1 = this.beta(j);
            if (that.degree() >= j) term2 = that.beta(j);
            if (Math.abs(term1) < EPSILON) term1 = 0.0;
            if (Math.abs(term2) < EPSILON) term2 = 0.0;
            if (term1 < term2) return -1;
            else if (term1 > term2) return +1;
        }
        return 0;
    }

    public static void main(String[] args) {
        double[] x = {10, 20, 40, 80, 160, 200};
        double[] y = {100, 350, 1500, 6700, 20160, 40000};
        PolynomialRegression regression = new PolynomialRegression(x, y, 3);

        System.out.println(regression);
    }
}
