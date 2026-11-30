/** Java side of tests/dz_sequence_parity.cpp (same LCG and sequence). */
public class DzSequenceParity {
  static long seed=20261130L;
  static int rnd(int n){ seed=(seed*1664525L+1013904223L)&0xffffffffL; return (int)((seed>>>8)%n); }
  public static void main(String[] a){
    StringBuilder sb=new StringBuilder();
    for(int run=0;run<400;run++){
      MotorFeasibility.State st=new MotorFeasibility.State(); int pl=0,pr=0;
      for(int k=0;k<120;k++){
        int kind=rnd(3);
        boolean valid=rnd(10)!=0;
        boolean stuckL=(run%10==0)||rnd(4)==0; boolean stuckR=(run%10==0)||rnd(4)==0;
        int fl=(pl!=0 && !stuckL)?(pl>0?1+rnd(8):-1-rnd(8)):0;
        int fr=(pr!=0 && !stuckR)?(pr>0?1+rnd(8):-1-rnd(8)):0;
        MotorFeasibility.Feedback fb=new MotorFeasibility.Feedback(valid,fl,fr);
        MotorFeasibility.Result r;
        if(kind==0){ int l0=rnd(61)-30; int r0=-l0+rnd(5)-2; r=MotorFeasibility.allocateRotation(l0,r0,pl,pr,fb,st,100); }
        else if(kind==1){ double b=rnd(450)/10.0, d=(rnd(801)-400)/10.0, cap=rnd(450)/10.0; r=MotorFeasibility.allocateForward(b,d,pl,pr,cap,fb,st,100,true); }
        else { double b=-rnd(350)/10.0, d=(rnd(801)-400)/10.0, cap=rnd(350)/10.0; r=MotorFeasibility.allocateReverse(b,d,pl,pr,cap,fb,st,100,true); }
        sb.append(run).append(' ').append(k).append(' ').append(r.left).append(' ').append(r.right).append(' ').append(r.status).append(' ')
          .append(r.boostLeft).append(' ').append(r.boostRight).append(' ').append(r.learnedLeft).append(' ').append(r.learnedRight).append(' ')
          .append(r.synced?1:0).append(' ').append(r.abort?1:0).append(' ')
          .append(st.infeasible).append(' ').append(st.pivotStall).append(' ').append(st.pivotHold).append('\n');
        if(r.abort || rnd(40)==0){ st.reset(); pl=pr=0; continue; }
        pl=r.left; pr=r.right;
      }
    }
    System.out.print(sb);
  }
}
