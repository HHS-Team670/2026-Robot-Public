package frc.team670.libs.utils;

import edu.wpi.first.wpilibj.AddressableLEDBuffer;

public class Color {

  private int r;
  private int g;
  private int b;

  /**
   * Calculates and returns the HSV (Hue, Saturation, Value) values of this color
   *
   * @return An array of integers representing the Hue, Saturation, and Value (HSV) values of the
   *     color based on the RGB values provided. The array contains three elements: the hue (h) at
   *     index 0, the saturation (s) at index 1, and the value (v) at index 2.
   */
  public int[] getHSV() {
    int h, s, v;
    double rNorm = r / 255.0;
    double gNorm = g / 255.0;
    double bNorm = b / 255.0;

    double cMax = Math.max(rNorm, Math.max(gNorm, bNorm));
    double cMin = Math.min(rNorm, Math.min(gNorm, bNorm));
    double delta = cMax - cMin;

    h = 0;
    if (delta == 0) {
      h = 0;
    } else if (cMax == rNorm) {
      h = (int) (60 * (((gNorm - bNorm) / delta) % 6));
    } else if (cMax == gNorm) {
      h = (int) (60 * (((bNorm - rNorm) / delta) + 2));
    } else {
      h = (int) (60 * (((rNorm - gNorm) / delta) + 4));
    }
    if (h < 0) {
      h += 360;
    }

    s = (cMax == 0) ? 0 : (int) (delta / cMax);
    v = (int) cMax;
    return new int[] {h, s, v};
  }

  /**
   * The function getRGB() returns an array containing the values of red, green, and blue
   * components.
   *
   * @return An array of integers representing the red, green, and blue values, in that order.
   */
  public int[] getRGB() {
    return new int[] {r, g, b};
  }

  /**
   * The getHEX function converts RGB values to a single hexadecimal value by packing them into a
   * single int
   *
   * @returninteger value that represents the RGB color in hexadecimal format.
   */
  public int getHEX() {
    int[] rgb = getRGB();

    int hex = rgb[0] << 16 | rgb[1] << 8 | rgb[2];

    return hex;
  }

  /**
   * Applies RGB values to an the entire AddressableLEDBuffer. Does not update the actual LED until
   * led.setData(AddressableLEDBuffer) is called.
   *
   * @param target An `AddressableLEDBuffer` object to apply the color to the LED Buffer
   */
  public void applyTo(AddressableLEDBuffer target) {
    applyTo(target, 0, target.getLength() - 1);
  }

  /**
   * Applies RGB values to a specified range of LEDs in an AddressableLEDBuffer. Does not update the
   * actual LED until led.setData(AddressableLEDBuffer) is called.
   *
   * @param target An `AddressableLEDBuffer` object to apply the color to the LED Buffer
   * @param startIndex The starting index in the AddressableLEDBuffer` where the color values should
   *     be applied.
   * @param size The number of LEDs to apply the target color to from the startIndex. Loops around
   *     to the start if it goes past the length of this buffer.
   */
  public void applyTo(AddressableLEDBuffer target, int startIndex, int size) {
    int length = target.getLength();

    for (int offset = 0; offset < size; offset++) {
      int i = (startIndex + offset) % length;
      target.setRGB(i, r, g, b);
    }
  }

  /**
   * Creates a new Color object from HSV
   *
   * @param h the Hue
   * @param s the Saturation
   * @param v the Value
   * @return the newly created Color object
   */
  public static Color fromHSV(double h, double s, double v) {
    Color color = new Color();

    int i = (int) (h * 6);
    double f = h * 6 - i;
    double p = v * (1 - s);
    double q = v * (1 - f * s);
    double t = v * (1 - (1 - f) * s);

    switch (i % 6) {
      case 0:
        color.r = (int) (v * 255);
        color.g = (int) (t * 255);
        color.b = (int) (p * 255);
        break;
      case 1:
        color.r = (int) (q * 255);
        color.g = (int) (v * 255);
        color.b = (int) (p * 255);
        break;
      case 2:
        color.r = (int) (p * 255);
        color.g = (int) (v * 255);
        color.b = (int) (t * 255);
        break;
      case 3:
        color.r = (int) (p * 255);
        color.g = (int) (q * 255);
        color.b = (int) (v * 255);
        break;
      case 4:
        color.r = (int) (t * 255);
        color.g = (int) (p * 255);
        color.b = (int) (v * 255);
        break;
      case 5:
        color.r = (int) (v * 255);
        color.g = (int) (p * 255);
        color.b = (int) (q * 255);
        break;
      default:
        throw new RuntimeException("Invalid hue value.");
    }
    return color;
  }

  /**
   * Creates a new Color object from a HEX code
   *
   * @param hex The color in hexidecimal format
   * @return The newly created Color object
   */
  public static Color fromHEX(int hex) {

    int r = (hex >> 16) & 0xFF;
    int g = (hex >> 8) & 0xFF;
    int b = hex & 0xFF;

    return fromRGB(r, g, b);
  }

  /**
   * Creates a new color from RGB values
   *
   * @param r red value
   * @param g green value
   * @param b blue value
   * @return the newly created Color object
   */
  public static Color fromRGB(int r, int g, int b) {
    Color color = new Color();
    color.r = r;
    color.g = g;
    color.b = b;
    return color;
  }

  /**
   * Sets the red value of this Color object
   *
   * @param r new red value
   */
  public void setR(int r) {
    this.r = r;
  }

  /**
   * Gets the red value of this Color object
   *
   * @return the red value
   */
  public int getR() {
    return r;
  }

  /**
   * Sets the green value of this Color object
   *
   * @param g new green value
   */
  public void setG(int g) {
    this.g = g;
  }

  /**
   * Gets the green value of this Color object
   *
   * @return the green value
   */
  public int getG() {
    return g;
  }

  /**
   * Sets the blue value of this Color object
   *
   * @param b new blue value
   */
  public void setB(int b) {
    this.b = b;
  }

  /**
   * Gets the blue value of this Color object
   *
   * @return the blue value
   */
  public int getB() {
    return b;
  }

  public static final Color WHITE = fromRGB(255, 255, 255);
  public static final Color RED = fromRGB(255, 0, 0);
  public static final Color ORANGE = fromRGB(105, 35, 5);
  public static final Color YELLOW = fromRGB(255, 165, 0);
  public static final Color GREEN = fromRGB(0, 255, 0);
  public static final Color DARK_GREEN = fromRGB(0, 50, 0);
  public static final Color BLUE = fromRGB(0, 0, 255);
  public static final Color PURPLE = fromRGB(157, 0, 255);
  public static final Color SEXY_PURPLE = fromRGB(113, 52, 235);
  public static final Color SPOOKY_ORANGE = fromHSV(3, 1, 1);
  public static final Color LEMONADE = fromRGB(230, 174, 34);
  public static final Color SEXY_BLUE = fromRGB(78, 30, 156);
  public static final Color LOVLEY_PINK = fromRGB(141, 93 / 3, 31 / 3);
  public static final Color ALGAY_GREEN = fromRGB(37, 243, 108);
  public static final Color OFF = fromHSV(0, 0, 0);
}
