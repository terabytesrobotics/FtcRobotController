import static java.lang.Math.*;

// TU14, figs 9-8 through 9-11. Inches, z up. In this section +u is horizontal outward.
final class Mouth {
    static final double SIN = .5, COS = sqrt(.75), Z = (53.5 + 65.6) / 2;
    // Approximate the front face at half the level outside span; undo its vertical component.
    static final double X = (42.91 / 2 - (Z - 43.95) * SIN) / COS;
    static final double Y = 25.5 / 2;

    record Point(double x, double y, double z) {}

    static Point aim(boolean red, boolean audience, double depth) {
        return new Point((audience ? 1 : -1) * (X - COS * depth), red ? -Y : Y, Z - SIN * depth);
    }
}
