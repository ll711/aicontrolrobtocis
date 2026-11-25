import java.util.*;
public class ExperimentalPolicyParity {
  public static void main(String[] args) throws Exception {
    float[][] leaves=ProcessingDynamicsExperiments.loadLeaves(args[0]);
    Scanner s=new Scanner(System.in).useLocale(Locale.US);
    StringBuilder result=new StringBuilder();
    while(s.hasNext()) {
      int mask=s.nextInt();float gain=s.nextFloat();boolean raw=s.nextInt()!=0;int action=s.nextInt();
      double angle=s.nextDouble();int pl=s.nextInt(),pr=s.nextInt();double goal=s.nextDouble(),remaining=s.nextDouble();
      ExperimentalTree2Policy p=new ExperimentalTree2Policy(leaves,(mask&1)!=0,(mask&2)!=0,(mask&4)!=0,(mask&8)!=0,(mask&16)!=0,gain);
      p.rawOnly=raw;
      TwoTreeController.Decision out=new TwoTreeController.Decision();out.action=action;out.angle=angle;out.features[7]=goal;out.features[8]=remaining;
      if(!p.apply(out,pl,pr))throw new AssertionError("invalid input");
      result.append(out.left).append(' ').append(out.right).append('\n');
    }
    System.out.print(result);
  }
}
