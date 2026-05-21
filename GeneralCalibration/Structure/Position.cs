using System;
using System.Collections.Generic;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace GeneralCalibration
{
    public class GcXyuPos
    {
        public float X { get; set; }
        public float Y { get; set; }
        public float U { get; set; }

        public GcXyuPos()
        {
        }

        public GcXyuPos(float x, float y, float u)
        {
            X = x;
            Y = y;
            U = u;
        }

        public GcXyuPos(double x, double y, double u)
        {
            X = (float)x;
            Y = (float)y;
            U = (float)u;
        }

        public override string ToString()
        {
            return $"X:{X} Y:{Y} U:{U}";
        }
    }

    public class GcXyPos
    {
        public float X { get; set; }
        public float Y { get; set; }

        public GcXyPos()
        {
        }

        public GcXyPos(float x, float y)
        {
            X = x;
            Y = y;
        }

        public GcXyPos(double x, double y)
        {
            X = (float)x;
            Y = (float)y;
        }

        public override string ToString()
        {
            return $"X:{X} Y:{Y}";
        }
    }
}
