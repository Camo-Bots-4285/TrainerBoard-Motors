package frc.CamoBots.Communication.DashBoard;

import frc.CamoBots.Communication.DashBoard.Elastic.NotificationLevel;

public class Notifier {

    public static void sendError(String title, String description) {
        sendCustom(3, title, description, 350, -1, 7000);
    }

    public static void sendWarning(String title, String description) {
        sendCustom(2, title, description, 350, -1, 7000);
    }

    public static void sendInfo(String title, String description) {
        sendInfo(title, description, 7.0);
    }

    public static void sendInfo(String title, String description, double displaySeconds) {
        sendCustom(1, title, description, 350, -1,
            (int) (displaySeconds * 1000));
    }

    public static void sendCustom(
        int levelInt,
        String title,
        String description,
        double width,
        double height,
        int displayTimeMillis
    ) {
        if (title == null || description == null) return;

        NotificationLevel level = switch (levelInt) {
            case 3 -> NotificationLevel.ERROR;
            case 2 -> NotificationLevel.WARNING;
            default -> NotificationLevel.INFO;
        };

        // Elastic
        Elastic.sendNotification(
            new Elastic.Notification(level, title, description)
                .withWidth(width)
                .withHeight(height)
                .withDisplayMilliseconds(displayTimeMillis)
        );

        // QDash
        QFRCLib.sendNotification(
            new QFRCLib.Notification(
                level.name(),
                title,
                description
            )
                .withWidth(width)
                .withHeight(height)
                .withDisplayMilliseconds(displayTimeMillis)
        );
    }

    public static void selectTab(String tabName) {
        if (tabName == null || tabName.isBlank()) return;

        Elastic.selectTab(tabName);
        QFRCLib.setTab(tabName);
    }

    public static void selectTab(int tabIndex) {
        if (tabIndex < 0) return;

        Elastic.selectTab(tabIndex);
    }
}