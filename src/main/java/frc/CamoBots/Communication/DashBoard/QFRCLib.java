// SPDX-FileCopyrightText: Copyright 2026 crueter
// SPDX-License-Identifier: BSD

package frc.CamoBots.Communication.DashBoard;

import java.util.ArrayDeque;
import java.util.Queue;

import org.wpilib.driverstation.DriverStation;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.PubSubOption;
import org.wpilib.networktables.StringPublisher;
import org.wpilib.networktables.StringArrayPublisher;
import org.wpilib.networktables.DoublePublisher;
import org.wpilib.networktables.StringTopic;

public final class QFRCLib {

    public enum ErrorLevel {
        Information, Warning, Critical
    }

    private static final NetworkTableInstance inst =
        NetworkTableInstance.getDefault();

    private static final StringPublisher tabPublisher =
        inst.getStringTopic("/QDash/Tab").publish();

    private static final StringArrayPublisher errorsPublisher =
        inst.getStringArrayTopic("/QDash/Errors").publish();

    private static final DoublePublisher matchTimePublisher =
        inst.getDoubleTopic("/QDash/Match Time").publish();

    private static final StringTopic notificationTopic =
        inst.getStringTopic("/QDash/RobotNotifications");

private static final StringPublisher notificationPublisher =
    notificationTopic.publish();

    private static final Queue<Error> errors = new ArrayDeque<>();

    private static int errorHistoryLength = 5;

    private QFRCLib() {}

    // ==============================================
    // ERRORS AND INFORMATION
    // ==============================================

    private static class Error {
        final String message;
        final ErrorLevel level;

        Error(String message, ErrorLevel level) {
            this.message = message;
            this.level = level;
        }
    }

    public static void reportError(ErrorLevel level, String message) {
        if (errorHistoryLength <= 0) return;

        errors.offer(new Error(message, level));

        while (errors.size() > errorHistoryLength) {
            errors.poll();
        }

        publishErrors();
    }

    private static void publishErrors() {
        String[] array = new String[errors.size() * 2];
        int i = 0;

        for (Error e : errors) {
            array[i++] = e.level.toString();
            array[i++] = e.message;
        }

        errorsPublisher.set(array);
    }

    public static void setErrorHistoryLength(int length) {
        errorHistoryLength = Math.max(0, length);

        while (errors.size() > errorHistoryLength) {
            errors.poll();
        }

        publishErrors();
    }

    // ==============================================
    // DASHBOARD TAB
    // ==============================================

    public static void setTab(String tabName) {
        tabPublisher.set(tabName);
    }

    // ==============================================
    // MATCH TIME
    // ==============================================

    /**
     * Call from Robot.robotPeriodic().
     * Replaces the old TimedRobot.addPeriodic() implementation.
     */
    public static void publishMatchTime() {
       // matchTimePublisher.set(DriverStation.getMatchTime());
    }

    // ==============================================
    // NOTIFICATIONS
    // ==============================================

    public static void sendNotification(Notification notification) {
        if (notification == null) return;

        String json = "{"
            + "\"level\":\"" + escapeJSON(notification.level) + "\","
            + "\"title\":\"" + escapeJSON(notification.title) + "\","
            + "\"description\":\"" + escapeJSON(notification.description) + "\","
            + "\"displayTime\":" + notification.displayTimeMillis + ","
            + "\"width\":" + notification.width + ","
            + "\"height\":" + notification.height
            + "}";

        notificationPublisher.set(json);
    }

    private static String escapeJSON(String value) {
        if (value == null) return "";

        return value.replace("\\", "\\\\")
                    .replace("\"", "\\\"")
                    .replace("\b", "\\b")
                    .replace("\f", "\\f")
                    .replace("\n", "\\n")
                    .replace("\r", "\\r")
                    .replace("\t", "\\t");
    }

    // ==============================================
    // NOTIFICATION OBJECT
    // ==============================================

    public static class Notification {

    private String level;
    private String title;
    private String description;
    private int displayTimeMillis;
    private double width;
    private double height;

        public Notification(String level, String title, String description) {
            this.level = level;
            this.title = title;
            this.description = description;
            this.displayTimeMillis = 5000;
            this.width = 350;
            this.height = -1;
        }

        public Notification withLevel(String level) {
            this.level = level;
            return this;
        }

        public Notification withWidth(double width) {
            this.width = width;
            return this;
        }

        public Notification withHeight(double height) {
            this.height = height;
            return this;
        }

        public Notification withDisplayMilliseconds(int millis) {
            this.displayTimeMillis = millis;
            return this;
        }
    }
}
