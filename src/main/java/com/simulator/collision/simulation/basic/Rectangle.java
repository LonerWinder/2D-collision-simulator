package com.simulator.collision.simulation.basic;

import com.simulator.collision.simulation.Vector2D;

public class Rectangle extends Element implements ConvexShape {
    private double height = 1;
    private double width = 1;
    private double max_box;

    public Rectangle(double length) {
        this.height = length;
        this.width = length;
        this.quantity();
    }

    public Rectangle(double height, double width) {
        this.height = height;
        this.width = width;
        this.quantity();
    }

    public void quantity() {
        this.area = this.height * this.width;
        if (this.density == 0) {
            this.mass = 0;
            this.InverseMass = 0;
        } else {
            this.mass = this.density * this.area;
            this.InverseMass = 1 / this.mass;
        }
        double hw = this.width * this.width + this.height * this.height;
        this.Inertia = this.mass * hw / 12;
        this.max_box = Math.sqrt(hw) / 2;
    }

    public AABB getAABB() {
        double x = position.getX(), y = position.getY();
        return new AABB(x - max_box, y - max_box, x + max_box, y + max_box);
    }

    /** 四個頂點（世界座標，逆時針） */
    @Override
    public Vector2D[] getVertices() {
        double c = Math.cos(this.angle), s = Math.sin(this.angle);
        double hw = this.width / 2, hh = this.height / 2;
        double[][] local = { { -hw, -hh }, { hw, -hh }, { hw, hh }, { -hw, hh } };
        Vector2D[] v = new Vector2D[4];
        for (int i = 0; i < 4; i++) {
            double lx = local[i][0], ly = local[i][1];
            v[i] = position.add(new Vector2D(lx * c - ly * s, lx * s + ly * c));
        }
        return v;
    }

    public double getHeight() {
        return this.height;
    }

    public double getWidth() {
        return this.width;
    }

    public double getLength() {
        return Math.max(this.height, this.width);
    }
}