using System.Reflection;
using Industrial.ShapeMatching.Internal;

internal static class ConstrainedPoseTests
{
    const BindingFlags Flags = BindingFlags.Static | BindingFlags.NonPublic;
    internal static void AngleEndpoints(Action<bool, string> require)
    {
        (double Raw, double Reference, double Min, double Max, double Expected)[] cases =
        [(350,0,-5,5,-5),(10,0,-5,5,5),(355,0,-5,5,-5),(5,0,-5,5,5),
         (170,-180,-185,-175,-185),(190,180,175,185,185),(350,360,355,365,355),(10,360,355,365,365)];
        var method = typeof(VendorVoteMatch).GetMethod("ClampAngleNear", Flags)!;
        foreach (var p in cases)
        {
            double actual = (double)method.Invoke(null, [p.Raw,p.Reference,p.Min,p.Max])!;
            require(actual == p.Expected, $"periodic constrained angle {p.Raw} in [{p.Min},{p.Max}]: {actual}");
        }
    }

    internal static void FixedSimilarity(Action<bool, string> require)
    {
        foreach (int side in new[] { -1, 1 }) foreach (int bias in new[] { -1, 1 })
        {
            // Six independent parabolic normal ridges. The target offsets are
            // exactly binary-representable; no fitted output defines truth.
            var points = new List<(double U,double V,double X,double Y)>();
            foreach (double u0 in new[] {25.0,50.0,75.0}) foreach (double v in new[] {-5.0,5.0})
            {
                double u = u0 * side;
                points.Add((u,v,128+u+bias*.005*u,128+v));
            }
            const int width=300,height=260;
            var magnitude = new float[width*height];
            foreach (var p in points)
            {
                int ix=(int)(128+p.U),iy=(int)(128+p.V);
                for(int y=iy-2;y<=iy+2;y++) for(int x=ix-3;x<=ix+3;x++)
                    magnitude[y*width+x]=(float)Math.Max(0,1000-100*(x-p.X)*(x-p.X));
            }
            var scene = new VendorVoteMatch.Scene {Width=width,Height=height,Magnitude=magnitude};
            var level = new VendorVoteMatch.Level {Width=100,Height=20,Count=6,
                Dx=points.Select(p=>(float)p.U).ToArray(),Dy=points.Select(p=>(float)p.V).ToArray(),
                Dir=new float[6],NormalX=Enumerable.Repeat(1.0,6).ToArray(),NormalY=new double[6]};
            var options = new VendorVoteMatch.SearchOptions(0,0,1,1,1,50,50,1,128,32,1,40,0);
            var fit = ((double Scale,double Angle,double X,double Y))typeof(VendorVoteMatch).GetMethod("Refine",Flags)!
                .Invoke(null,[scene,level,1.0,0.0,128.0,128.0,1,options,null])!;
            double expectedX=points.Average(p=>p.X-p.U),expectedY=points.Average(p=>p.Y-p.V);
            double cost=points.Average(p=>Math.Pow(fit.X+p.U-p.X,2));
            double optimum=points.Average(p=>Math.Pow(expectedX+p.U-p.X,2));
            require(Math.Abs(fit.Scale-1)<1e-12&&Math.Abs(fit.Angle)<1e-12,"fixed similarity dimensions changed");
            require(Math.Abs(fit.X-expectedX)<1e-6&&Math.Abs(fit.Y-expectedY)<1e-6,"center uses discarded free similarity scale");
            require(cost<=optimum+1e-10,"constrained center has higher independent normal loss");
        }
    }
}
