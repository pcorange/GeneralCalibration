using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace GeneralCalibration
{
    public class GcPrResult
    {
        public float X { get; set; }
        public float Y { get; set; }
        public float Angle { get; set; }

        public GcPrResult()
        {
        }

        public GcPrResult(float x, float y, float angle)
        {
            X = x;
            Y = y;
            Angle = angle;
        }

        public GcPrResult(double x, double y, double angle)
        {
            X = (float)x;
            Y = (float)y;
            Angle = (float)angle;
        }

        public override string ToString()
        {
            return $"X:{X} Y:{Y} Angle:{Angle}";
        }

    }
}
