package com.simulator.collision.simulation.basic;

import com.simulator.collision.simulation.Vector2D;

public abstract class Element {
    protected Vector2D position = new Vector2D(0, 0);
    protected Vector2D velocity = new Vector2D(0, 0);
    public double angle = 0;
    protected double omega = 0;
    protected double density = 1;
    protected double staticFriction = 0.5;
    protected double dynamicFriction = 0.3;

    protected double area;
    protected double mass;
    protected double InverseMass;
    protected double Inertia;

    public void setDensity(double density) {
        this.density = density;
        this.quantity();
    }

    public void setPosition(Vector2D position) {
        this.position = position;
    }

    public void setVelocity(Vector2D velocity) {
        this.velocity = velocity;
    }

    public void setAngle(double angle) {
        this.angle = angle;
    }

    public void setOmega(double omega) {
        this.omega = omega;
    }

    public void setStaticFriction(double staticFriction) {
        this.staticFriction = staticFriction;
    }

    public void setDynamicFriction(double dynamicFriction) {
        this.dynamicFriction = dynamicFriction;
    }

    public Vector2D getPosition() {
        return this.position;
    }

    public Vector2D getVelocity() {
        return velocity;
    }

    public double getAngle() {
        return this.angle;
    }

    public double getOmega() {
        return this.omega;
    }

    public double getMass() {
        return this.mass;
    }

    public double getInertia() {
        return this.Inertia;
    }

    public double getInverseMass() {
        return this.InverseMass;
    }

    public double getInverseInertia() {
        return (this.Inertia == 0) ? 0 : 1 / this.Inertia;
    }

    public double getStaticFriction() {
        return staticFriction;
    }

    public double getDynamicFriction() {
        return dynamicFriction;
    }

    abstract void quantity();

    abstract public AABB getAABB();

    public void move(double dt) {
        this.position = this.position.add(velocity.mul(dt));
        this.angle = this.angle + this.omega * dt;
    }

    public void accelerate(Vector2D acceleration, double alpha, double dt) {
        this.velocity = this.velocity.add(acceleration.mul(dt));
        this.omega = this.omega + alpha * dt;
    }
}
