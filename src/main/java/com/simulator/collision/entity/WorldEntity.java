package com.simulator.collision.entity;

import jakarta.persistence.*;

@Entity
@Table(name = "worlds")
public class WorldEntity {
    @Id // 主鍵
    @GeneratedValue(strategy = GenerationType.IDENTITY) // MySQL AUTO_INCREMENT
    private Long id;

    @Column(nullable = false, length = 100)
    private String name;

    private double gravityX = 0;
    private double gravityY = -9.81;
    private double e = 0.8; // restitution coefficient
    private int maxIterations = 8; // maximum iterations for collision resolution
    private double timeStep = 0.016; // time step for simulation

    public Long getId() {
        return id;
    }

    public void setId(Long id) {
        this.id = id;
    }

    public String getName() {
        return name;
    }

    public void setName(String name) {
        this.name = name;
    }

    public double getGravityX() {
        return gravityX;
    }

    public void setGravityX(double gravityX) {
        this.gravityX = gravityX;
    }

    public double getGravityY() {
        return gravityY;
    }

    public void setGravityY(double gravityY) {
        this.gravityY = gravityY;
    }

    public double getE() {
        return e;
    }

    public void setE(double e) {
        this.e = e;
    }

    public int getMaxIterations() {
        return maxIterations;
    }

    public void setMaxIterations(int maxIterations) {
        this.maxIterations = maxIterations;
    }

    public double getTimeStep() {
        return timeStep;
    }

    public void setTimeStep(double timeStep) {
        this.timeStep = timeStep;
    }
}
