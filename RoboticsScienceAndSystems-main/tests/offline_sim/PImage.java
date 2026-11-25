/** Headless stand-in for processing.core.PImage (pixels + get only). */
public class PImage {
  public int width,height; public int[] pixels;
  public PImage(int w,int h,int format){width=w;height=h;pixels=new int[w*h];}
  public int get(int x,int y){return pixels[y*width+x];}
}
