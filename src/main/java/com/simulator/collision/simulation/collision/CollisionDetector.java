package com.simulator.collision.simulation.collision;

import java.util.Map;
import java.util.HashMap;
import java.util.List;
import java.util.function.BiFunction;

import com.simulator.collision.simulation.basic.*;

import com.simulator.collision.simulation.collision.Algorithm.*;

public class CollisionDetector {

    // 就是這一行——表格本身
    private final Map<List<Class<?>>, BiFunction<Element, Element, Boolean>> table = new HashMap<>();

    private void register(Class<? extends Element> typeA, Class<? extends Element> typeB,
            BiFunction<Element, Element, Boolean> fn) {
        table.put(List.of(typeA, typeB), fn);
        if (typeA != typeB) {
            table.put(List.of(typeB, typeA), (a, b) -> fn.apply(b, a));
        }
    }

    public CollisionDetector(double restitution) {
        Ball_Ball BallBall = new Ball_Ball(restitution);
        register(Ball.class, Ball.class, (a, b) -> BallBall.main((Ball) a, (Ball) b));
        Ball_Rectangle BallRectangle = new Ball_Rectangle(restitution);
        register(Ball.class, Rectangle.class, (a, b) -> BallRectangle.main((Ball) a, (Rectangle) b));
        Rectangle_Rectangle RectangleRectangle = new Rectangle_Rectangle(restitution);
        register(Rectangle.class, Rectangle.class, (a, b) -> RectangleRectangle.main((Rectangle) a, (Rectangle) b));

        // 三角形
        Ball_Triangle BallTriangle = new Ball_Triangle(restitution);
        register(Ball.class, Triangle_R.class, (a, b) -> BallTriangle.main((Ball) a, (Triangle_R) b));
        Polygon_Polygon<Triangle_R, Triangle_R> TriangleTriangle = new Polygon_Polygon<>(restitution);
        register(Triangle_R.class, Triangle_R.class,
                (a, b) -> TriangleTriangle.main((Triangle_R) a, (Triangle_R) b));
        Polygon_Polygon<Triangle_R, Rectangle> TriangleRectangle = new Polygon_Polygon<>(restitution);
        register(Triangle_R.class, Rectangle.class,
                (a, b) -> TriangleRectangle.main((Triangle_R) a, (Rectangle) b));
    }

    public boolean detect(Element a, Element b) {
        // 1. 用兩個物件的「實際類別」組成 key
        List<Class<?>> key = List.of(a.getClass(), b.getClass());

        // 2. 查 map，拿到對應的碰撞函式
        BiFunction<Element, Element, Boolean> fn = table.get(key);

        // 3. 沒註冊這個配對（例如 Ball-Triangle 還沒寫），就當作不碰撞
        if (fn == null)
            return false;

        // 4. 執行，例如 ballBall.main((Ball) a, (Ball) b)
        return fn.apply(a, b);
    }
}
