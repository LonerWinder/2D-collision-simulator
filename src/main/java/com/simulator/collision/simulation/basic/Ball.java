package com.simulator.collision.simulation.basic;

public class Ball extends Element {
    private double radius = 1;

    public Ball(double radius) {
        this.radius = radius;
        this.quantity();
    }

    public void quantity() {
        this.area = Math.PI * this.radius * this.radius;
        if (this.density == 0) {
            this.mass = 0;
            this.InverseMass = 0;
        } else {
            this.mass = this.density * this.area;
            this.InverseMass = 1 / this.mass;
        }
        this.Inertia = 0.5 * this.mass * this.radius * this.radius;
    }

    public AABB getAABB() {
        double x = this.position.getX(), y = this.position.getY();
        return new AABB(x - radius, y - radius, x + radius, y + radius);
    }

    public double getRadius() {
        return this.radius;
    }
}
