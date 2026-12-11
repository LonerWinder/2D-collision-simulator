package com.simulator.collision.simulation;

public class Vector2D {
    private double x;
    private double y;

    public Vector2D(double x, double y) {
        this.x = x;
        this.y = y;
    }

    public Vector2D() {
        this.x = 0;
        this.y = 0;
    }

    public double getX() {
        return this.x;
    }

    public double getY() {
        return this.y;
    }

    public Vector2D add(Vector2D other) {
        return new Vector2D(this.x + other.x, this.y + other.y);
    }

    public Vector2D sub(Vector2D other) {
        return new Vector2D(this.x - other.x, this.y - other.y);
    }

    public Vector2D mul(double k) {
        return new Vector2D(this.x * k, this.y * k);
    }

    public double dot(Vector2D other) {
        return this.x * other.x + this.y * other.y;
    }

    public double cross(Vector2D other) {
        return this.x * other.y - this.y * other.x;
    }

    public double abs() {
        return Math.sqrt(this.x * this.x + this.y * this.y);
    }

    public boolean zero() {
        if (this.x == 0 && this.y == 0) {
            return true;
        }
        return false;
    }

    public double dist(Vector2D other) {
        Vector2D diff = this.sub(other);
        return diff.abs();
    }

    public void show() {
        System.out.printf("(%f\t, %f\t)%n", this.x, this.y);
    }

    public Vector2D nor() {
        if (this.zero()) {
            return this;
        }
        double r = 1 / this.abs();
        return this.mul(r);
    }

    public Vector2D vertical() {
        return new Vector2D(-this.y, this.x);
    }

    public double angle() {
        return Math.atan2(this.y, this.x);
    }
}
