/** Minimal headless subset of processing.core.PApplet used by the physics PDE
 * files. Math helpers copy Processing 4 semantics (float, same formulas) so
 * trajectories reproduce the archived Processing rollouts. Drawing calls are
 * no-ops: the offline harness never renders. Linux-only fallback for machines
 * without the bundled Processing 4 / Java 17 runtime. */
public class PAppletStub {
  public static final float PI=(float)Math.PI, TWO_PI=(float)(2.0*Math.PI), HALF_PI=(float)(Math.PI/2.0);
  public static final int CENTER=3, RGB=1;
  public static final float cos(float a){return (float)Math.cos(a);}
  public static final float sin(float a){return (float)Math.sin(a);}
  public static final float radians(float d){return d*((float)Math.PI/180.0f);}
  public static final int floor(float v){return (int)Math.floor(v);}
  public static final float map(float v,float a,float b,float c,float d){return c+(d-c)*((v-a)/(b-a));}
  public static final float constrain(float v,float lo,float hi){return v<lo?lo:(v>hi?hi:v);}
  public static final int constrain(int v,int lo,int hi){return v<lo?lo:(v>hi?hi:v);}
  public final float brightness(int rgb){
    int r=(rgb>>16)&0xff,g=(rgb>>8)&0xff,b=rgb&0xff; return Math.max(r,Math.max(g,b));
  }
  public void pushMatrix(){} public void popMatrix(){} public void pushStyle(){} public void popStyle(){}
  public void translate(float x,float y){} public void rotate(float a){}
  public void fill(float g){} public void fill(float r,float g,float b){}
  public void stroke(float g){} public void stroke(float r,float g,float b){} public void strokeWeight(float w){}
  public void noStroke(){} public void rectMode(int m){}
  public void ellipse(float a,float b,float c,float d){} public void line(float a,float b,float c,float d){}
  public void rect(float a,float b,float c,float d){} public void triangle(float a,float b,float c,float d,float e,float f){}
}
