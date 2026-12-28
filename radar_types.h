#ifndef RADAR_TYPES_H
#define RADAR_TYPES_H

#include <Arduino.h>

struct Cpx {
    float r, i;

    Cpx(float a = 0, float b = 0)
        : r(a), i(b) {}

    Cpx operator+(const Cpx& o) const {
        return Cpx(r + o.r, i + o.i);
    }

    Cpx operator-(const Cpx& o) const {
        return Cpx(r - o.r, i - o.i);
    }

    Cpx operator*(float s) const {
        return Cpx(r * s, i * s);
    }

    Cpx operator*(const Cpx& o) const {
        return Cpx(
            r * o.r - i * o.i,
            r * o.i + i * o.r
        );
    }

    Cpx conj() const {
        return Cpx(r, -i);
    }

    float abs2() const {
        return r * r + i * i;
    }

    float abs() const {
        return sqrtf(abs2());
    }

    Cpx operator/(const Cpx& o) const {
        float d = o.abs2();

        if (d < 1e-10f)
            return Cpx();

        return Cpx(
            (r * o.r + i * o.i) / d,
            (i * o.r - r * o.i) / d
        );
    }
};

struct Flight {
    char icao[8];
    char callsign[12];
    char country[28];
    char squawk[8];

    float lat;
    float lon;
    float velocity;
    float heading;

    int altFt;
    int speedKts;
    int verticalFpm;

    uint32_t updatedMs;
};

#endif
