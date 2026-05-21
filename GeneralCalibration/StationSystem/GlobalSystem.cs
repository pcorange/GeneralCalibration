using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using System.Threading.Tasks;

namespace GeneralCalibration.StationSystem
{
    public class GlobalSystem
    {
        public static Action<string, string> Log;

        public static void SetConfigDir(string dir)
        {
            Global.DataDir = dir;
            if (Directory.Exists(dir) == false)
                Directory.CreateDirectory(dir);
        }

    }
}
