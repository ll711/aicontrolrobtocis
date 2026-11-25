/** Simulator-only factorial policy. Never referenced by the default firmware.
 * Measured leaves are loaded by the experiment runner from the unchanged model
 * header. Gains act on differential PWM only; the nominal base never increases.
 */
public final class ExperimentalTree2Policy implements TwoTreeController.MotorPolicy {
  public final float[][] leaves;
  public final boolean interpolation, zeroAnchor, deadband, envelope, speedScale;
  public final float differentialGain;
  public ExperimentalTree2Policy(float[][] table,boolean i,boolean z,boolean d,boolean e,boolean s,float g) {
    leaves=table;interpolation=i;zeroAnchor=z;deadband=d;envelope=e;speedScale=s;differentialGain=g;
  }
  static double clamp(double x,double lo,double hi) { return Math.max(lo,Math.min(hi,x)); }
  static int pwm(double x) { return (int)Math.copySign(Math.floor(Math.abs(clamp(x,-100,100))+.5),x); }
  public float raw(float angle) {
    int k=0;while(k<leaves.length-1 && angle>leaves[k][0]) k++;
    return leaves[k][2];
  }
  public float interpolate(float angle) {
    int k=0, last=leaves.length-1;
    if(angle<=leaves[0][1]) return leaves[0][2];
    if(angle>=leaves[last][1]) return leaves[last][2];
    while(k<last && angle>leaves[k][0]) k++;
    if(angle<leaves[k][1]) k--;
    float a=leaves[k][1],b=leaves[k+1][1],p=leaves[k][2],q=leaves[k+1][2];
    if(zeroAnchor && a<0 && b>0) {
      if(angle<0) {b=0;q=0;} else {a=0;p=0;}
    }
    return p+(angle-a)/(b-a)*(q-p);
  }
  public float difference(float angle,int signal,int prevL,int prevR) {
    return differenceAtGain(angle,signal,prevL,prevR,differentialGain);
  }
  public float differenceAtGain(float angle,int signal,int prevL,int prevR,float gain) {
    if(signal<0) return TreeModels.difference(angle,signal,prevL,prevR); // fixed deployed reverse
    float magnitude=Math.abs(angle),sign=angle>0?-1f:1f;
    if(deadband && magnitude<=0.00628318531f) return 0;
    float value=interpolation?interpolate(angle):raw(angle);
    // Sign guard retained in all forward arms; the deliberately unguarded raw
    // CART is a distinct version, created with rawOnly in the harness.
    value=sign*Math.max(0f,sign*value)*gain;
    if(envelope) value=sign*Math.min(Math.abs(value),90f*Math.max(0f,magnitude-0.00628318531f));
    return value;
  }
  public boolean rawOnly=false;
  public boolean apply(TwoTreeController.Decision out,int prevL,int prevR) {
    out.left=out.right=0;
    if(out.action==TreeModels.STOP)return true;
    double a=out.angle%(2*Math.PI);
    if(a<=-Math.PI)a+=2*Math.PI;if(a>Math.PI)a-=2*Math.PI;
    if(out.action==TreeModels.ROTATE) {
      double turn=clamp(45*a,-35,35);out.left=pwm(turn);out.right=pwm(-turn);return true;
    }
    if(Math.abs(prevL)>100 || Math.abs(prevR)>100)return false;
    int signal=out.action==TreeModels.FORWARD?1:-1;
    float diff=rawOnly && signal>0?raw((float)a):difference((float)a,signal,prevL,prevR);
    double base=(signal>0?45:-35)*clamp(Math.cos(a),0,1)
      *clamp(Math.max(out.features[7],out.features[8])/TreeModels.LOOKAHEAD,0,1);
    // Keep exactly the unamplified speed-scale request at the same angle. Gain
    // experiments cannot improve turning by silently increasing average PWM.
    float reference=rawOnly?raw((float)a):differenceAtGain((float)a,signal,prevL,prevR,1f);
    if(signal>0 && speedScale) base*=TreeModels.forwardSpeedScale((float)a,reference);
    double limit=2*(100-Math.abs(base)),d=clamp(diff,-limit,limit);
    out.left=pwm(base-d/2);out.right=pwm(base+d/2);return true;
  }
}
