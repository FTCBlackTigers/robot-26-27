package org.firstinspires.ftc.teamcode.subsystems;

import static org.junit.Assert.assertEquals;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.junit.Test;

import java.lang.reflect.Proxy;

public class FlowerTest {
    private double servo = Double.NaN;
    private boolean hubAnswers = true;

    @Test
    public void aLostCommandIsSentAgain() {
        Servo fake = (Servo) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{Servo.class}, (p, m, a) -> {
            if (m.getName().equals("setPosition") && hubAnswers) servo = (Double) a[0];
            return null;
        });
        Flower flower = new Flower(new HardwareMap(null, null) {
            @Override
            public <T> T tryGet(Class<? extends T> type, String name) {
                return type.cast(fake);
            }
        }, (Telemetry) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[]{Telemetry.class}, (p, m, a) -> null));
        assertEquals(Flower.CLOSED, servo, 0);

        hubAnswers = false;
        flower.open();
        flower.periodic();
        assertEquals("lost", Flower.CLOSED, servo, 0);
        hubAnswers = true;
        flower.periodic();
        assertEquals(Flower.OPEN, servo, 0);
    }
}
