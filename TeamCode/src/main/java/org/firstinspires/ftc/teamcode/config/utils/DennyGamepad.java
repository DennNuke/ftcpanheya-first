package org.firstinspires.ftc.teamcode.config.utils;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.button.GamepadButton;
import com.seattlesolvers.solverslib.gamepad.ButtonReader;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys.Button;

import java.util.HashMap;

/**
 * An extended gamepad for more advanced toggles, key events,
 * and other control processors.
 */
public class DennyGamepad extends GamepadEx {

    /**
     * The constructor, that contains the gamepad object from the
     * opmode.
     *
     * @param gamepad the gamepad object from the opmode
     */
    public DennyGamepad(Gamepad gamepad) {
        super(gamepad);
    }
    @Override
    public double getTrigger(GamepadKeys.Trigger trigger) {
        if(trigger == null)return 0;
        double triggerValue = 0;
        switch (trigger) {
            case LEFT_TRIGGER:
                triggerValue = gamepad.left_trigger;
                break;
            case RIGHT_TRIGGER:
                triggerValue = gamepad.right_trigger;
                break;
            default:
                break;
        }
        return triggerValue;
    }
    @Override
    public boolean getButton(Button button) {
        if(button == null) return false;
        boolean buttonValue = false;
        switch (button) {
            case A:
            case CROSS:
                buttonValue = gamepad.a;
                break;
            case B:
            case CIRCLE:
                buttonValue = gamepad.b;
                break;
            case SQUARE:
            case X:
                buttonValue = gamepad.x;
                break;
            case TRIANGLE:
            case Y:
                buttonValue = gamepad.y;
                break;
            case LEFT_BUMPER:
                buttonValue = gamepad.left_bumper;
                break;
            case RIGHT_BUMPER:
                buttonValue = gamepad.right_bumper;
                break;
            case DPAD_UP:
                buttonValue = gamepad.dpad_up;
                break;
            case DPAD_DOWN:
                buttonValue = gamepad.dpad_down;
                break;
            case DPAD_LEFT:
                buttonValue = gamepad.dpad_left;
                break;
            case DPAD_RIGHT:
                buttonValue = gamepad.dpad_right;
                break;
            case BACK:
                buttonValue = gamepad.back;
                break;
            case START:
                buttonValue = gamepad.start;
                break;
            case OPTIONS:
                buttonValue = gamepad.options;
                break;
            case LEFT_STICK_BUTTON:
                buttonValue = gamepad.left_stick_button;
                break;
            case RIGHT_STICK_BUTTON:
                buttonValue = gamepad.right_stick_button;
                break;
            case PS:
                buttonValue = gamepad.ps;
                break;
            case SHARE:
                buttonValue = gamepad.share;
                break;
            case TOUCHPAD:
                buttonValue = gamepad.touchpad;
                break;
            case TOUCHPAD_FINGER_1:
                buttonValue = gamepad.touchpad_finger_1;
                break;
            case TOUCHPAD_FINGER_2:
                buttonValue = gamepad.touchpad_finger_2;
                break;
            default:
                buttonValue = false;
                break;
        }
        return buttonValue;
    }
}