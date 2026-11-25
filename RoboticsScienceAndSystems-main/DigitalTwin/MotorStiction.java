/** Simulator-only static-friction / dead-zone hypothesis layered on the
 * calibrated forward mapping (DIGITALTWIN_DYNAMICS=deadzone). Not a measured
 * model: thresholds are parameters (-Dstiction.left.start=.. etc.).
 * A stopped wheel stays at 0 until |PWM| >= start; a turning wheel stops as soon
 * as |PWM| < sustain or the sign reverses. Reverse uses the same magnitudes
 * (no reverse calibration exists). Defaults = physically reported dead zone
 * left 20 / right 23 used for both start and sustain. */
public final class MotorStiction {
  public final float leftStart, leftSustain, rightStart, rightSustain;
  private boolean leftMoving=false, rightMoving=false;
  private int leftSign=0, rightSign=0;
  public long stalledLeft=0, stalledRight=0;
  static float prop(String key,float fallback){
    String v=System.getProperty(key,""); if(v.length()==0){String e=System.getenv(key.toUpperCase().replace('.','_'));if(e!=null)v=e;}
    return v.length()==0?fallback:Float.parseFloat(v);
  }
  public MotorStiction(){
    leftSustain=prop("stiction.left.sustain",20f); rightSustain=prop("stiction.right.sustain",23f);
    leftStart=Math.max(leftSustain,prop("stiction.left.start",20f)); rightStart=Math.max(rightSustain,prop("stiction.right.start",23f));
  }
  public void reset(){leftMoving=rightMoving=false;leftSign=rightSign=0;stalledLeft=stalledRight=0;}
  /** @return true when this wheel produces motion for the commanded PWM. */
  public boolean left(float pwm){
    int s=pwm>0?1:pwm<0?-1:0; float m=Math.abs(pwm);
    if(leftMoving && (s!=leftSign || m<leftSustain)) leftMoving=false;
    if(!leftMoving && s!=0 && m>=leftStart){leftMoving=true;leftSign=s;}
    if(!leftMoving && s!=0) stalledLeft++;
    return leftMoving;
  }
  public boolean right(float pwm){
    int s=pwm>0?1:pwm<0?-1:0; float m=Math.abs(pwm);
    if(rightMoving && (s!=rightSign || m<rightSustain)) rightMoving=false;
    if(!rightMoving && s!=0 && m>=rightStart){rightMoving=true;rightSign=s;}
    if(!rightMoving && s!=0) stalledRight++;
    return rightMoving;
  }
}
