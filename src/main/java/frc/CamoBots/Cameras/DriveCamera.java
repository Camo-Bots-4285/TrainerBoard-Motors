package frc.CamoBots.Cameras;

import org.wpilib.vision.stream.CameraServer;
import org.wpilib.vision.camera.UsbCamera;

/**
 * DriveCamera
 *
 * Handles initialization of a USB camera for driver viewing
 * or vision assistance.
 *
 * @author CD
 * @since 2027 FRC
 */
public class DriveCamera {

    private final UsbCamera m_Camera;

    /**
     * Initializes a USB camera and starts automatic capture.
     *
     * @param cameraID USB camera device ID.
     * @param frameRate Desired FPS.
     * @param widthPixels Image width.
     * @param heightPixels Image height.
     */
    public DriveCamera(int cameraID, int frameRate, int widthPixels, int heightPixels) {

        m_Camera = CameraServer.startAutomaticCapture(cameraID);

        m_Camera.setFPS(frameRate);
        m_Camera.setResolution(widthPixels, heightPixels);
    }

    /**
     * Returns the initialized USB camera.
     */
    public UsbCamera getCamera() {
        return m_Camera;
    }
}