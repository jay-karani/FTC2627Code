package org.firstinspires.ftc.teamcode.util;

import java.util.Map;
import java.util.TreeMap;

// Linear lookup table, clamps to the first/last point outside the range.
public class InterpLUT {
    private final TreeMap<Double, Double> table = new TreeMap<>();

    public InterpLUT(double[] xs, double[] ys) {
        for (int i = 0; i < Math.min(xs.length, ys.length); i++) table.put(xs[i], ys[i]);
    }

    public double get(double x) {
        Map.Entry<Double, Double> low = table.floorEntry(x);
        Map.Entry<Double, Double> high = table.ceilingEntry(x);
        if (low == null) return high.getValue();
        if (high == null) return low.getValue();
        if (low.getKey().equals(high.getKey())) return low.getValue();
        double t = (x - low.getKey()) / (high.getKey() - low.getKey());
        return low.getValue() + t * (high.getValue() - low.getValue());
    }
}
