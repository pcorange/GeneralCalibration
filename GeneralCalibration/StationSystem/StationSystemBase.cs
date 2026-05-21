using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using OpenCvSharp;

namespace GeneralCalibration.StationSystem
{
    public class StationSystemBase
    {
        internal string StationSystemName { get; set; }

        internal void Log(string content)
        {
            string name = (new StackTrace()).GetFrame(1).GetMethod().Name;
            GlobalSystem.Log?.Invoke("General-Calibration", $"{StationSystemName}::{name}::{content}");
            Console.WriteLine($"{StationSystemName}::{name}::{content}");
        }

        public StationSystemBase(string name)
        {
            StationSystemName = name;
        }

        internal string GetStoragePath()
        {
            if (Global.DataDir.EndsWith(@"\"))
                return Global.DataDir + $"{StationSystemName}.json";
            else
                return Global.DataDir + "\\" + $"{StationSystemName}.json";
        }
    }
}
