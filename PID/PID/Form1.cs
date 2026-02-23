/****************************************************************************************************/
/*                                                                                                  */
/* Created By Robert Oldroyd (Xera Systems, Inc) - Copyright 2023                                   */
/* Contact robert@xerasystems.com                                                                   */
/*                                                                                                  */
/* This is a simple PID Controller Simulator.  It is meant to be used as a learning tool for those  */
/* new to PID Control.  It is not meant to be a production ready controller, but rather a tool to   */
/* help people understand how the various parameters of a PID controller affect the response of a   */
/* system.  It is also meant to be a tool for people to experiment with different tuning methods    */
/* and see how they affect the response of the system.  It is also meant to be a tool for people to */
/* experiment with different types of disturbances and see how the controller responds to them.     */
/*                                                                                                  */
/* The process being simulated is a simple first order system with a time constant and a delay.     */
/*                                                                                                  */
/* Ideas for improvement include, but not limited to, multiple control loops, multiple setpoints,   */
/* more complex processes, and more complex disturbances. Models of different devices e.g. motors   */
/* pumps, heaters, etc. could be added to make it more realistic.  The ability to add noise and     */
/* a feedforward term.  The ability to save and load tuning.                                         */
/*                                                                                                  */
/*                                                                                                   */
/*                                                                                                  */
/****************************************************************************************************/

using System;
using System.Collections.Generic;
using System.ComponentModel;
using System.Data;
using System.Drawing;
using System.Linq;
using System.Text;
using System.Threading.Tasks;
using System.Windows.Forms;

using System.Collections;
using PID.Properties;

namespace PID
{
    public partial class Form1 : Form
    {
        // Create the double buffered panels for the charts
        DBPanel Chart;
        DBPanel ChartCVP;
        DBPanel ChartCVI;
        DBPanel ChartCVD;

        // Create the variables for the PID Controller
        Boolean bDisturb = false;

        // Simulation Parameters
        Int32 MAXPTS = 875;         //Number of points to display on the chart. This is in pixels. But really needs to be auto calculated based on the size of the chart and the timebase.
        Int32 TIMEBASE = 100;       //ms
        Double CV = 0.0;            //CV is the outout of the PID Controller
        Double PrevPV, PV = 0.0;    //PV is the process variable or simulated MV
        float P,I,D = 0.0F;
        float Gain, TConst, Delay;
        Int32 PrevError, Error, SumError, DeltaError = 0;
        Int32 Counter, DeltaTimeCounter = 0;

        Double TargetSP, RampedSP = 0.0;

        Double CVP = 0;
        Double CVI = 0;
        Double CVD = 0;

        ArrayList mySPArray;
        ArrayList myPVArray;
        ArrayList myERRArray;
        ArrayList myCVArray;
        ArrayList myCVPArray;
        ArrayList myCVIArray;
        ArrayList myCVDArray;


        public Form1()
        {
            InitializeComponent();

            Counter = 0;

            //Make sure the picture boxes are hidden until needed
            pictureBox1.Hide();
            pictureBox2.Hide();
            pictureBox3.Hide();

            //Initialize the ArrayLists for the charts
            mySPArray = new ArrayList(MAXPTS);
            for (int i = 0; i < MAXPTS; i++) mySPArray.Add(0);
            myPVArray = new ArrayList(MAXPTS);
            for (int i = 0; i < MAXPTS; i++) myPVArray.Add(0);
            myERRArray = new ArrayList(MAXPTS);
            for (int i = 0; i < MAXPTS; i++) myERRArray.Add(0);
            myCVArray = new ArrayList(MAXPTS);
            for (int i = 0; i < MAXPTS; i++) myCVArray.Add(0);
            myCVPArray = new ArrayList(MAXPTS);
            for (int i = 0; i < MAXPTS; i++) myCVPArray.Add(0);
            myCVIArray = new ArrayList(MAXPTS);
            for (int i = 0; i < MAXPTS; i++) myCVIArray.Add(0);
            myCVDArray = new ArrayList(MAXPTS);
            for (int i = 0; i < MAXPTS; i++) myCVDArray.Add(0);

            //Initialize the double buffered panels for the charts
            Chart = new DBPanel();
            Chart.BackColor = Color.White;
            Chart.Location = new Point(216, 8);
            Chart.Size = new Size(MAXPTS, 400);
            //Chart.BackColor = Color.White;
            Chart.BorderStyle = BorderStyle.Fixed3D;
            Chart.Paint += Chart_Paint;
            Chart.Show();
            this.Controls.Add(Chart);

            //Proportional Output Chart
            ChartCVP = new DBPanel();
            ChartCVP.BackColor = Color.White;
            ChartCVP.Location = new Point(216, 409);
            ChartCVP.Size = new Size(MAXPTS, 100);
            //ChartCVP.BackColor = Color.White;
            ChartCVP.BorderStyle = BorderStyle.Fixed3D;
            //ChartCVP.BackgroundImage = resources.GetObject
            ChartCVP.Paint += ChartCVP_Paint;
            ChartCVP.Show();
            this.Controls.Add(ChartCVP);

            ChartCVI = new DBPanel();
            ChartCVI.BackColor = Color.White;
            ChartCVI.Location = new Point(216, 510);
            ChartCVI.Size = new Size(MAXPTS, 100);
            ChartCVI.BackColor = Color.White;
            ChartCVI.BorderStyle = BorderStyle.Fixed3D;
            ChartCVI.Paint += ChartCVI_Paint;
            ChartCVI.Show();
            this.Controls.Add(ChartCVI);

            ChartCVD = new DBPanel();
            ChartCVD.BackColor = Color.White;
            ChartCVD.Location = new Point(216, 611);
            ChartCVD.Size = new Size(MAXPTS, 100);
            ChartCVD.BackColor = Color.White;
            ChartCVD.BorderStyle = BorderStyle.Fixed3D;
            ChartCVD.Paint += ChartCVD_Paint; 
            ChartCVD.Show();
            this.Controls.Add(ChartCVD);



            lblSP.Text = trackBar1.Value.ToString("0.0");
            lblMV.Text = trackBar2.Value.ToString("0.0");
            lblErr.Text = trackBar3.Value.ToString("0.0");

            timer1.Enabled = true;
            timer1.Interval = TIMEBASE;
            timer1.Stop();

        }

        private void ChartCVP_Paint(object sender, PaintEventArgs e)
        {
            Point[] cvpPoints = new Point[MAXPTS];
            for (int i = MAXPTS - 1, x = 0; i >= 0; i--)
            {
                cvpPoints[i].X = x;
                cvpPoints[i].Y = (Int32)(Convert.ToDouble(myCVPArray[i]) * -0.5) + 50;



                x++;
            }

            Graphics g = e.Graphics;
            g.DrawString("CP: " + lblCVP.Text, new Font("Arial", 14), new SolidBrush(Color.Black), 10.0f, 10.0f);
            g.DrawLines(new Pen(new SolidBrush(Color.Black), 2), cvpPoints);
            

        }

        private void ChartCVI_Paint(object sender, PaintEventArgs e)
        {
            Point[] cviPoints = new Point[MAXPTS];
            for (int i = MAXPTS - 1, x = 0; i >= 0; i--)
            {
                cviPoints[i].X = x;
                cviPoints[i].Y = (Int32)(Convert.ToDouble(myCVIArray[i]) * -0.5) + 50;


                x++;
            }

            Graphics g = e.Graphics;
            g.DrawString("CI: " + lblCVI.Text, new Font("Arial", 14), new SolidBrush(Color.Black), 10.0f, 10.0f);
            g.DrawLines(new Pen(new SolidBrush(Color.Black), 2), cviPoints);

        }

        private void ChartCVD_Paint(object sender, PaintEventArgs e)
        {
            Point[] cvdPoints = new Point[MAXPTS];
            for (int i = MAXPTS - 1, x = 0; i >= 0; i--)
            {
                cvdPoints[i].X = x;
                cvdPoints[i].Y = (Int32)(Convert.ToDouble(myCVDArray[i]) * -0.5) + 50;

                x++;
            }

            Graphics g = e.Graphics;
            g.DrawString("CD: " + lblCVD.Text, new Font("Arial", 14), new SolidBrush(Color.Black), 10.0f, 10.0f);
            g.DrawLines(new Pen(new SolidBrush(Color.Black), 2), cvdPoints);

        }

        private void Chart_Paint(object sender, PaintEventArgs e)
        {

            // Setpoint Data
            Point[] spPoints = new Point[MAXPTS];
            Point[] pvPoints = new Point[MAXPTS];
            Point[] errPoints = new Point[MAXPTS];
            Point[] cvPoints = new Point[MAXPTS];

            for (int i = MAXPTS - 1, x = 0; i >= 0; i--)
            {
                spPoints[i].X = x;
                pvPoints[i].X = x;
                errPoints[i].X = x;
                cvPoints[i].X = x;

                spPoints[i].Y = (Int32)mySPArray[i] * -2 + 200;
                pvPoints[i].Y = (Int32)myPVArray[i] * -2 + 200;
                errPoints[i].Y = (Int32)myERRArray[i] * -2 + 200;
                cvPoints[i].Y = (Int32)myCVArray[i] * -2 + 200;

                x++;
            }

            Graphics g = e.Graphics;
            g.DrawString("SP: " + lblSP.Text, new Font("Arial", 14), new SolidBrush(Color.Blue), 10.0f, 10.0f);
            g.DrawString("PV: " + lblMV.Text, new Font("Arial", 14), new SolidBrush(Color.Green), 100.0f, 10.0f);
            g.DrawString("ERR: " + lblErr.Text, new Font("Arial", 14), new SolidBrush(Color.Red), 200.0f, 10.0f);
            g.DrawString("CV: " + lblCV.Text, new Font("Arial", 14), new SolidBrush(Color.Black), 300.0f, 10.0f);


            g.DrawLines(new Pen(new SolidBrush(Color.Blue), 2), spPoints);
            g.DrawLines(new Pen(new SolidBrush(Color.Green), 2), pvPoints);
            //g.DrawLines(new Pen(new SolidBrush(Color.Red), 2), errPoints);
            //g.DrawLines(new Pen(new SolidBrush(Color.Black), 2), cvPoints);
        }

        private void timer1_Tick(object sender, EventArgs e)
        {

            if (cbxRamp.Checked == true)
            {

                //Create an intergrated signal
                if (TargetSP < RampedSP)
                {

                    RampedSP -= 1;

                }
                else if (TargetSP > RampedSP)
                {

                    RampedSP += 1;
                }
                else
                { 
                
                    //Don't need to do anything
                
                }

                trackBar1.Value = Convert.ToInt32(RampedSP);

            }
            else
            {
                trackBar1.Value = Convert.ToInt32(TargetSP);
                

            }

            lblSP.Text = trackBar1.Value.ToString("0.0");


            // Insert values into the appropriate array list
            mySPArray.Insert(0, (object)trackBar1.Value);
            //label2.Text = mySPArray.Count.ToString();
            if (mySPArray.Count > MAXPTS-1) mySPArray.RemoveAt(MAXPTS-1);

            // Do the Math for the Control Loop
            //Error = SP - MV
            if (bDisturb)
            {
                PV *= 1.2;
                bDisturb = false;
            }


            
            //Capture error based on Differential Time
            if (DeltaTimeCounter > D / ((Double)TIMEBASE / 1000.0))
            {
                DeltaError = Error - PrevError;
                PrevError = Error;
                DeltaTimeCounter = 0;
            }

            

            DeltaTimeCounter++;


            Error = trackBar1.Value - (Int32)PV;//trackBar2.Value;

          
            //Error = (Int32)TargetSP - (Int32)PV;//trackBar2.Value;


            if (checkBox1.Checked)
            {    //Clamp the Integrator
                if (SumError > 2000)
                    SumError = 2000;
                else if (SumError < -2000)
                    SumError = -2000;
            }
            
            SumError += Error;
           // if (Math.Abs(SumError) > 10000) SumError = SumError;


            

            //Process Data
            


            //Update Error data array and the Error Trackbar visual
            myERRArray.Insert(0, (object)Error);
            if (Error > 100)
                trackBar3.Value = 100;
            else if (Error < -100)
                trackBar3.Value = -100;
            else
                trackBar3.Value = Error;

            lblErr.Text = Error.ToString("0.0");


            
            //Calculate the PID Output
            if (cbxP.Checked) CVP = Error * P;
            //if (cbxI.Checked && I > 0) CVI = SumError / I;
            if (cbxI.Checked) CVI = SumError * I;
            if (cbxD.Checked) CVD = DeltaError * D; //* 10; //RAO 2/23/2023 for test


            if (CVP > 1000) CVP = 1000;
            if (CVP < -1000) CVP = -1000;

            if (CVI > 1000) CVI = 1000;
            if (CVI < -1000) CVI = -1000;

            if (CVD > 1000) CVD = 1000;
            if (CVD < -1000) CVD = -1000;


            CV = CVP + CVI + CVD;
            


            Int32 intCV = Convert.ToInt32(CV);
            
            Int32 intCVP = Convert.ToInt32(CVP);
            if (intCVP > 200) intCVP = 200;
            if (intCVP < -200) intCVP = -200;

            Int32 intCVI = Convert.ToInt32(CVI);
            if (intCVI > 200) intCVI = 200;
            if (intCVI < -200) intCVI = -200;

            Int32 intCVD = Convert.ToInt32(CVD);
            if (intCVD > 200) intCVD = 200;
            if (intCVD < -200) intCVD = -200;

            //Update PID Controller Output array and the Error Trackbar visual
            myCVArray.Insert(0, (object)intCV);
            if (myCVArray.Count > MAXPTS - 1) myCVArray.RemoveAt(MAXPTS - 1);

            myCVPArray.Insert(0, (object)intCVP);
            if (myCVPArray.Count > MAXPTS - 1) myCVPArray.RemoveAt(MAXPTS - 1);

            myCVIArray.Insert(0, (object)intCVI);
            if (myCVIArray.Count > MAXPTS - 1) myCVIArray.RemoveAt(MAXPTS - 1);

            myCVDArray.Insert(0, (object)intCVD);
            if (myCVDArray.Count > MAXPTS - 1) myCVDArray.RemoveAt(MAXPTS - 1);



            lblCV.Text = CV.ToString("0.0");
            lblCVP.Text = CVP.ToString("0.0");
            lblCVI.Text = CVI.ToString("0.0");
            lblCVD.Text = CVD.ToString("0.0");


            // Now to mimic the process
            Int32 NbDelaySamples = 1 + (Int32)((Double)Delay / ((Double)timer1.Interval / 1000.0));

            PrevPV = PV;
            PV = (Double)((Int32)myCVArray[NbDelaySamples]*(Double)Gain * (1 - Math.Exp(-1 / (Double)TConst)));
            PV -= PrevPV*(-Math.Exp(-1/(Double)TConst));


            if (PV > 100)
                trackBar2.Value = 100;
            else if (PV < -100)
                trackBar2.Value = -100;
            else
                trackBar2.Value = (Int32)PV;

            //Update MV data array and the MV Trackbar visual
            myPVArray.Insert(0, (object)trackBar2.Value);
            lblMV.Text = trackBar2.Value.ToString("0.0");





            Chart.Refresh();
            ChartCVP.Refresh();
            ChartCVI.Refresh();
            ChartCVD.Refresh();


            Counter += 1;
            if (Counter > 999999) Counter = 1;
            lblCounter.Text = Counter.ToString();
            //panel1.Refresh();

        }

            
        //private void panel1_Paint(object sender, PaintEventArgs e)
        //{

        //    return;
        //    // Setpoint Data
        //    Point[] spPoints = new Point[MAXPTS];
        //    Point[] mvPoints = new Point[MAXPTS];
        //    Point[] errPoints = new Point[MAXPTS];
        //    Point[] cvPoints = new Point[MAXPTS];

        //    for (int i = MAXPTS-1, x=0; i >= 0; i--)
        //    {
        //        spPoints[i].X = x;
        //        mvPoints[i].X = x;
        //        errPoints[i].X = x;
        //        cvPoints[i].X = x;

        //        spPoints[i].Y = (Int32)mySPArray[i] * -2 + 200;
        //        mvPoints[i].Y = (Int32)myMVArray[i] * -2 + 200;
        //        errPoints[i].Y = (Int32)myERRArray[i] * -2 + 200;
        //        cvPoints[i].Y = (Int32)myCVArray[i] * -2 + 200;
                
        //        x++;
        //    }
            
        //    Graphics g = e.Graphics;
        //    g.DrawString(lblSP.Text, new Font("Arial",14),new SolidBrush(Color.Blue),10.0f,10.0f);
        //    g.DrawString(lblMV.Text, new Font("Arial", 14), new SolidBrush(Color.Green), 10.0f, 25.0f);
        //    g.DrawString(lblErr.Text, new Font("Arial", 14), new SolidBrush(Color.Red), 10.0f, 40.0f);
        //    g.DrawString(lblCV.Text, new Font("Arial", 14), new SolidBrush(Color.Black), 10.0f, 55.0f);


        //    g.DrawLines(new Pen(new SolidBrush(Color.Blue), 2), spPoints);
        //    g.DrawLines(new Pen(new SolidBrush(Color.Green), 2), mvPoints);
        //    g.DrawLines(new Pen(new SolidBrush(Color.Red), 2), errPoints);
        //    g.DrawLines(new Pen(new SolidBrush(Color.Black), 2), cvPoints);
        //}


        private void trackBar1_Scroll(object sender, EventArgs e)
        {
            lblSP.Text = trackBar1.Value.ToString("0.0");
        }

        private void trackBar2_Scroll(object sender, EventArgs e)
        {
            lblMV.Text = trackBar2.Value.ToString("0.0");
        }

        private void trackBar3_Scroll(object sender, EventArgs e)
        {
            lblErr.Text = trackBar3.Value.ToString("0.0");
        }

        private void button1_Click(object sender, EventArgs e)
        {
            //if (trackBar1.Value > 90)
            //    trackBar1.Value = 100;
            //else
            //    trackBar1.Value += 10;

            TargetSP = 33.0;
            //trackBar1.Value = 33;
            //lblSP.Text = trackBar1.Value.ToString("0.0");
        }

        private void button2_Click(object sender, EventArgs e)
        {
            //if (trackBar1.Value < 10)
            //    trackBar1.Value = 0;
            //else
            //    trackBar1.Value -= 10;

            TargetSP = 25.0;
            
            //trackBar1.Value = 25;
            //lblSP.Text = trackBar1.Value.ToString("0.0");
        }

        private void button4_Click(object sender, EventArgs e)
        {

            TargetSP = 50.0;

            //trackBar1.Value = 50;
            //lblSP.Text = trackBar1.Value.ToString("0.0");
        }

        private void button3_Click(object sender, EventArgs e)
        {
            //trackBar1.Value = 0;
            //lblSP.Text = trackBar1.Value.ToString("0.0");
            TargetSP = 0.0;

        }

        

        private void btnStartStop_Click(object sender, EventArgs e)
        {
            if (btnStartStop.Text == "START")
            {
                btnStartStop.Text = "STOP";
                timer1.Start();
            }
            else
            {
                btnStartStop.Text = "START";
                timer1.Stop();
            }
        }

        private void button5_Click(object sender, EventArgs e)
        {

            CVP = 0;
            CVI = 0;
            CVD = 0;

            Gain = (float)0.47;
            tbarPVGain.Value = (Int32)(Gain * 500);
            lblGain.Text = Gain.ToString("0.00");

            TConst = (float)0.4;
            tbarPVTC.Value = (Int32)(TConst * 500);
            lblTc.Text = TConst.ToString("0.00");

            Delay = (float)0.25;
            tbarPVDelay.Value = (Int32)(Delay * 500);
            lblDelay.Text = Delay.ToString("0.00");

            P = (float)0.8;
            trackBar6.Value = (Int32)(P*200);
            lblP.Text = P.ToString("0.00");

            I = (float)0.6;
            trackBar5.Value = (Int32)(I*200);
            lblI.Text = I.ToString("0.00");

            D = (float)0.0;
            trackBar4.Value = (Int32)(D*200);
            lblD.Text = D.ToString("0.00");

        }

        private void button7_Click(object sender, EventArgs e)
        {
            //Disturbance
            if (!bDisturb)
                bDisturb = true;



        }

        private void button8_Click(object sender, EventArgs e)
        {

            pictureBox3.Hide();
            pictureBox2.Hide();
            pictureBox1.Show();
        }

        private void pictureBox1_Click(object sender, EventArgs e)
        {
            pictureBox1.Hide();
        }

        private void button9_Click(object sender, EventArgs e)
        {

            pictureBox1.Hide();
            pictureBox2.Show();
            pictureBox3.Hide();

        }

        private void button10_Click(object sender, EventArgs e)
        {
            pictureBox1.Hide();
            pictureBox2.Hide();
            pictureBox3.Show();
        }

        private void pictureBox3_Click(object sender, EventArgs e)
        {
            pictureBox3.Hide();
        }

        private void pictureBox2_Click(object sender, EventArgs e)
        {
            pictureBox2.Hide();
        }

        private void button6_Click(object sender, EventArgs e)
        {
            cbxD.Checked = false;
            cbxI.Checked = false;
            cbxP.Checked = false;

            trackBar1.Value = 0;
            lblSP.Text = trackBar1.Value.ToString();
        }

        private void trackBar9_Scroll(object sender, EventArgs e)
        {
            Gain = tbarPVGain.Value / 500.0F;
            lblGain.Text = Gain.ToString("0.00");
        }

        private void trackBar8_Scroll(object sender, EventArgs e)
        {
            TConst = tbarPVTC.Value / 500.0F;
            lblTc.Text = TConst.ToString("0.00");
        }

        private void trackBar7_Scroll(object sender, EventArgs e)
        {

            Delay = tbarPVDelay.Value / 500.0F;
            lblDelay.Text = Delay.ToString("0.00");
        }

        private void cbxI_CheckedChanged(object sender, EventArgs e)
        {
            if (cbxI.Checked) SumError = 0;

        }


        /* C function implementing the simplest lowpass:
 *
 *      y(n) = x(n) + x(n-1)
 *
 */
        private double simplp(double[] x, double[] y,
                       int M, double xm1)
        {
            int n;
            y[0] = x[0] + xm1;
            for (n = 1; n < M; n++)
            {
                y[n] = x[n] + x[n - 1];
            }
            return x[M - 1];
        }

        private void trackBar4_Scroll(object sender, EventArgs e)
        {
            D = trackBar4.Value / 200.0f;
            lblD.Text = D.ToString("0.00");
        }

        private void trackBar6_Scroll(object sender, EventArgs e)
        {

            P = trackBar6.Value / 200.0f;
            lblP.Text = P.ToString("0.00");
        }

        private void trackBar5_Scroll(object sender, EventArgs e)
        {
            I = trackBar5.Value / 200.0f;
            lblI.Text = I.ToString("0.00");
        }
    }

    class DBPanel : Panel
    {
        public DBPanel()
        {
            SetStyle(ControlStyles.OptimizedDoubleBuffer, true);
            SetStyle(ControlStyles.AllPaintingInWmPaint, true);
        }
    }

}

