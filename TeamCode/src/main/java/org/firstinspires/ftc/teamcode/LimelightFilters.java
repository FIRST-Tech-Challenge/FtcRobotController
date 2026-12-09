package org.firstinspires.ftc.teamcode;

public class LimelightFilters {
    private static double prevTx = 0;
    private static double prevTy = 0;

    // Smoothing factor: 0.1 (heavy smoothing/slower response) to 0.9 (light smoothing/faster response)
    private static final double ALPHA = 0.25;

    public static double filterTx(double rawTx) {
        prevTx = (ALPHA * rawTx) + ((1.0 - ALPHA) * prevTx);
        return prevTx;
    }

    public static double filterTy(double rawTy) {
        prevTy = (ALPHA * rawTy) + ((1.0 - ALPHA) * prevTy);
        return prevTy;
    }
}