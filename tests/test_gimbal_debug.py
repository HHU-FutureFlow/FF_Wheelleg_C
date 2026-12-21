"""测试两板共用的波形约定及两套控制入口，不连接设备。"""
from test_gimbal_control import exercise, root, run


def waveforms():
    dirs = [root / b / 'application/debug_mode' for b in ('chassis', 'gimbal')]
    for file in ('gimbal_wave.c', 'gimbal_wave.h', 'axis_test.h'):
        assert (dirs[0]/file).read_bytes() == (dirs[1]/file).read_bytes()
    run(r"""
#include "gimbal_wave.c"
#define close_to(a,b) assert(fabsf((a)-(b)) < 1e-4f)
int main(void) {
    WaveConfig c = {WAVE_SINE, WAVE_SPEED, 2, 1, 0, .25f, 0};
    WaveState s = {12, 0, 0};
    float y;
    assert(WaveNext(&s,c,250,&y)); close_to(y,2);
    c.period=2;
    assert(WaveNext(&s,c,250,&y)); close_to(y,2);
    assert(WaveNext(&s,c,750,&y)); close_to(y,0);
    c.type=WAVE_SQUARE; c.loop=WAVE_ANGLE; c.offset=1;
    assert(WaveNext(&s,c,750,&y)); close_to(y,11);
    c.phase=PI;
    assert(WaveNext(&s,c,750,&y)); close_to(y,15);
    c.duty=1;assert(!WaveNext(&s,c,750,&y));
    c.type=WAVE_RAMP; c.phase=0;
    float targets[]={13,14,15,14,13,12,11,12,13};
    for(unsigned i=0;i<9;i++) {
        assert(WaveNext(&s,c,1750+250*i,&y)); close_to(y,targets[i]);
    }
    c.type=3; assert(!WaveNext(&s,c,3750,&y));
    c.type=0; c.amp=NAN; assert(!WaveNext(&s,c,3750,&y));
    puts("waveforms OK");
}
""", dirs[:1])


if __name__ == '__main__':
    waveforms()
    exercise(True)
