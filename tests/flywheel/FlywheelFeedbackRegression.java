package org.firstinspires.ftc.teamcode.methods;

public final class FlywheelFeedbackRegression {
    private static void check(boolean value, String message) {
        if (!value) throw new AssertionError(message);
    }

    public static void main(String[] args) {
        FlywheelFeedback f = new FlywheelFeedback();
        double position = 0, square = 0;
        int samples = 0;
        for (int i=0;i<100;i++) {
            double t=i*.02;
            if(i>0) position+=1407*.02;
            f.update(t, -(int)Math.round(position), -1400, -1);
            if(i<7) check(!Double.isFinite(f.smooth()), "Warmup cannot masquerade as valid raw feedback");
            if(i>20) { square+=Math.pow(f.smooth()-1407,2);samples++; }
        }
        check(Math.sqrt(square/samples)<3, "Resolve sub-five-tick speed from integer positions");
        check(f.fast()==1400 && Math.abs(f.smooth()-1407)<3, "Raw and position channels retain distinct meanings");
        position+=1300*.02;
        f.update(2, -(int)Math.round(position), -1300, -1);
        check(f.smooth()>1380 && f.controlVelocity(1407)==1300 && f.recovering(),
                "Fast control responds to a contact while the smooth channel still looks ready");
        for(int i=1;i<=25;i++) {
            position+=1407*.02;
            f.update(2+i*.02, -(int)Math.round(position), -1400, -1);
            f.controlVelocity(1407);
            if(i<10) check(f.recovering(), "Do not hand back before the post-contact window fills");
        }
        check(!f.recovering() && Math.abs(f.controlVelocity(1407)-1407)<3, "Return to smooth regulation after recovery");
        f.update(3, -(int)Math.round(position), -1400, -1);
        check(!Double.isFinite(f.smooth()) && !Double.isFinite(f.controlVelocity(1407)), "Stale gaps invalidate control, never fall back silently");
        f.update(3.02, 0, Double.NaN, -1);
        check(!Double.isFinite(f.fast()) && !Double.isFinite(f.smooth()), "Invalid fast data invalidates the measurement");

        SynchronizedFeed feed=new SynchronizedFeed();
        feed.setMode(SynchronizedFeed.Mode.PACED);
        for(int i=0;i<20;i++) feed.update(i*.02,true,true,1407,1407,1440,true,1407,Math.max(0,i*.02-.2));
        check(feed.state()==SynchronizedFeed.State.FEED,"Reach feeding with both channels ready");
        feed.update(.4,true,true,1407,1407,1440,true,1300,.2);
        check(feed.shotDetected() && feed.shotCount()==1 && feed.state()==SynchronizedFeed.State.RECOVER
                && !feed.intakeEnabled() && feed.transferTarget()==0, "Fast contact immediately pauses the next ball");
        for(int i=1;i<=9;i++) {
            feed.update(.4+i*.02,true,true,1407,1407,1440,true,1407,.2+i*.02);
            check(feed.state()==SynchronizedFeed.State.RECOVER && feed.shotCount()==1,
                    "A pre-contact smooth value cannot release recovery or double-count contact");
        }
        for(int i=10;i<=14;i++) feed.update(.4+i*.02,true,true,1407,1407,1440,true,1407,.2+i*.02);
        check(feed.state()==SynchronizedFeed.State.RAMP_TRANSFER, "Resume after fresh window plus recovery dwell");
        for(int i=15;i<25;i++) feed.update(.4+i*.02,true,true,1407,1407,1440,true,1407,.2+i*.02);
        feed.update(.9,true,true,1407,1407,1440,true,1300,.7);
        check(feed.shotCount()==2,"Re-arm for a distinct second contact");
        for(int i=1;i<10;i++) feed.update(.9+i*.02,true,true,1407,Double.NaN,1440,true,1300,Double.NaN);
        check(feed.state()==SynchronizedFeed.State.RECOVER && !feed.intakeEnabled(), "Missing feedback never releases feed");
        feed.update(1.92,true,true,1407,Double.NaN,1440,true,1300,Double.NaN);
        check(feed.state()==SynchronizedFeed.State.RECOVER && !feed.intakeEnabled(), "Missing feedback waits beyond the former deadline");
        feed.update(10,true,true,1407,1350,1440,true,1350,9.8);
        check(feed.state()==SynchronizedFeed.State.RECOVER && feed.transferTarget()==0,
                "Valid but unrecovered feedback stays paused indefinitely");
        feed.update(10.02,true,true,1407,1407,1440,true,1407,.8);
        check(feed.state()==SynchronizedFeed.State.RECOVER, "Long elapsed time cannot bypass window freshness");
        feed.update(10.04,true,true,1407,1407,1440,true,1407,9.84);
        feed.update(10.10,true,true,1407,1407,1440,true,1407,9.9);
        check(feed.state()==SynchronizedFeed.State.RAMP_TRANSFER,
                "Late recovery still resumes after fresh feedback and dwell");
        feed.update(10.12,false,true,1407,1407,1440,true,1407,9.92);
        check(feed.state()==SynchronizedFeed.State.IDLE && feed.transferTarget()==0,
                "Operator cancellation still stops feeding after a long recovery");

        SynchronizedFeed timestamps=new SynchronizedFeed();
        timestamps.setMode(SynchronizedFeed.Mode.PACED);
        for(int i=0;i<20;i++) timestamps.update(i*.02,true,true,1407,1407,1440,true,1407,0);
        timestamps.update(.4,true,true,1407,1407,1440,true,1300,.2);
        timestamps.update(.7,true,true,1407,1407,1440,true,1407,.399);
        check(timestamps.state()==SynchronizedFeed.State.RECOVER,
                "Elapsed time and recovered velocities alone cannot accept a window containing pre-contact samples");
        timestamps.update(.76,true,true,1407,1407,1440,true,1407,.56);
        timestamps.update(.80,true,true,1407,1407,1440,true,1407,.60);
        check(timestamps.state()==SynchronizedFeed.State.RECOVER,"Fresh data still requires recovery dwell");
        timestamps.update(.82,true,true,1407,1407,1440,true,1407,.62);
        check(timestamps.state()==SynchronizedFeed.State.RAMP_TRANSFER,"Resume only after actual window freshness and stable speeds");

        SynchronizedFeed newest=new SynchronizedFeed();
        newest.setMode(SynchronizedFeed.Mode.PACED);
        for(int i=0;i<20;i++) newest.update(i*.02,true,true,1407,1407,1440,true,1407,0);
        newest.update(.4,true,true,1407,1407,1440,true,1300,.2);
        newest.update(.42,true,true,1407,1407,1440,true,1407,.22);
        newest.update(.5,true,true,1407,1407,1440,true,1300,.3);
        check(newest.shotCount()==2,"Count a distinct re-armed contact during recovery");
        newest.update(.64,true,true,1407,1407,1440,true,1407,.44);
        newest.update(.69,true,true,1407,1407,1440,true,1407,.49);
        check(newest.state()==SynchronizedFeed.State.RECOVER,"Freshness is anchored to the latest contact, not the first one");
        System.out.println("Position200 precision, warmup/staleness, fast recovery, contact separation and paced freshness checks passed");
    }
}
