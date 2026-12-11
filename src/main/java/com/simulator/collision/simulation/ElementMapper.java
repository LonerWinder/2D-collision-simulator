package com.simulator.collision.simulation;

import com.simulator.collision.entity.ElementEntity;

import com.simulator.collision.simulation.basic.Ball;
import com.simulator.collision.simulation.basic.Element;
import com.simulator.collision.simulation.basic.Rectangle;
import com.simulator.collision.simulation.basic.Triangle_R;

public class ElementMapper {
    public static Element toElement(ElementEntity e) {
        Element element = switch (e.getType()) {
            case "BALL" -> new Ball(e.getRadius());
            case "RECTANGLE" -> new Rectangle(e.getHeight(), e.getWidth());
            case "TRIANGLE" -> new Triangle_R(e.getWidth(), e.getHeight());
            default -> throw new IllegalArgumentException("Unknown type: " + e.getType());
        };
        element.setDensity(e.getDensity()); // setDensity 裡面會自動呼叫 quantity()，重算質量
        element.setPosition(new Vector2D(e.getPosX(), e.getPosY()));
        element.setVelocity(new Vector2D(e.getVelX(), e.getVelY()));
        element.setAngle(e.getAngle());
        element.setOmega(e.getOmega());
        element.setStaticFriction(e.getStaticFriction());
        element.setDynamicFriction(e.getDynamicFriction());
        return element;
    }
}
