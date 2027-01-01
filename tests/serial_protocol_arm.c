/* Included by protocol_arm.c: exercise actual parser, queue and control gates. */
/* 协议 v3 CMD01（17B DATA，LEN=0x11）：
 * yaw=12.5 pitch=-3.75 fire=1 yaw_omega=30.0 pitch_omega=-10.0 */
static const uint8_t aim_example[] = {
    0xAA,0x55,1,0x11,
    0,0,0x48,0x41,
    0,0,0x70,0xC0,
    1,
    0,0,0xF0,0x41,
    0,0,0x20,0xC1,
    0xDE};
static const uint8_t status_query[] = {0xAA,0x55,2,0,2};
static const uint8_t attitude_query[] = {0xAA,0x55,3,0,3};
static const uint8_t stop_on[] = {0xAA,0x55,4,1,1,6};
static const uint8_t stop_off[] = {0xAA,0x55,4,1,0,5};
static const uint8_t stop_bad[] = {0xAA,0x55,4,1,2,7};
static const uint8_t feedback_query[] = {0xAA,0x55,6,0,6};
static void serial_reply(uint8_t cmd, uint16_t size)
{
    uint8_t *p, i, sum = 0; uint16_t len;
    CHECK(pc_tx_peek(&p, &len)); CHECK(len == size);
    CHECK(p[0] == 0xAA && p[1] == 0x55 && p[2] == cmd && p[3] == size - 5);
    for (i = 2; i < len - 1; ++i) sum += p[i];
    CHECK(sum == p[len - 1]); pc_tx_pop();
}
static void serial_reset(void)
{
    pc_link_reset_isr(); pc_process_rx();
    CHECK(usbreceive(stop_off, sizeof(stop_off)));
    serial_reply(4, 6);
}
static void test_serial_protocol(void)
{
    uint32_t i, j, before; uint8_t *p, bad[64], packet[24]; uint16_t len;
    float yaw_deg, pitch_deg, yaw_omega, pitch_omega; uint8_t fresh;
    pc_referee_status_t state = {257, 513, 37.5f, 0, 1};
    tick = 100;
    serial_reset();
    CHECK(!usbreceive(NULL, 100)); CHECK(!usbreceive(aim_example, 0));
    /* CMD04 协议 v3：参数非法返回 result=0x01 且不改变锁存状态。 */
    CHECK(!pc_stop_active());
    CHECK(usbreceive(stop_bad, sizeof(stop_bad)));
    CHECK(!pc_stop_active());
    CHECK(pc_tx_peek(&p, &len) && len == 6 && p[2] == 4 && p[3] == 1 && p[4] == 0x01);
    pc_tx_pop();
    /* Golden frame and every possible USB segmentation. */
    for (i = 1; i < sizeof(aim_example); ++i) {
        serial_reset();
        CHECK(!usbreceive(aim_example, (uint16_t)i));
        CHECK(usbreceive(aim_example + i, sizeof(aim_example) - i));
        CHECK(pc_take_aim_snapshot_ex(&yaw_deg, &pitch_deg,
            &yaw_omega, &pitch_omega, &fresh));
        CHECK(yaw_deg == 12.5f && pitch_deg == -3.75f &&
              yaw_omega == 30.0f && pitch_omega == -10.0f &&
              fresh && pc_fire_requested());
        CHECK(!pc_take_aim_snapshot_ex(&yaw_deg, &pitch_deg,
            &yaw_omega, &pitch_omega, &fresh));
        CHECK(yaw_deg == 0 && pitch_deg == 0 &&
              yaw_omega == 0 && pitch_omega == 0);
        serial_reply(1, 5); CHECK(!pc_tx_peek(&p, &len));
    }
    serial_reset();
    for (i = 0; i < sizeof(aim_example); ++i) usbreceive(aim_example + i, 1);
    CHECK(pc_take_aim(&yaw_deg, &pitch_deg) && yaw_deg == 12.5f); serial_reply(1, 5);
    /* No single corrupted bit may execute a command. Following valid data resyncs. */
    for (i = 0; i < sizeof(aim_example); ++i) for (j = 0; j < 8; ++j) {
        serial_reset(); memcpy(packet, aim_example, sizeof(aim_example)); packet[i] ^= 1u << j;
        usbreceive(packet, sizeof(aim_example)); CHECK(!pc_fire_requested());
        CHECK(!pc_tx_peek(&p, &len));
        usbreceive(aim_example, sizeof(aim_example));
        CHECK(pc_fire_requested()); serial_reply(1, 5);
    }
    serial_reset();
    /* 旧 9 字节 CMD01 帧（LEN=9）在 v3 下必须按 LEN 不符丢弃。 */
    {
        static const uint8_t old_aim[] = {0xAA,0x55,1,9,0,0,0x48,0x41,0,0,0x70,0xC0,1,0xC4};
        CHECK(!usbreceive(old_aim, sizeof(old_aim)));
        CHECK(!pc_fire_requested() && !pc_tx_peek(&p, &len));
    }
    serial_reset();
    /* Unknown CMD=FF/LEN=FF must not wait for an oversized payload. */
    bad[0]=0xAA; bad[1]=0x55; bad[2]=0xFF; bad[3]=0xFF;
    usbreceive(bad, 4); CHECK(usbreceive(status_query, 5)); serial_reply(2, 19);
    /* Embedded valid frames inside a bad frame, preserving trailing bytes. */
    serial_reset();
    bad[0]=0xAA; bad[1]=0x55; bad[2]=1; bad[3]=9;
    memcpy(bad+4, status_query, 5); memcpy(bad+9, attitude_query, 5);
    usbreceive(bad, 14); serial_reply(2, 19); serial_reply(3, 10);
    /* Referee wire layout is explicit int32/float32/bool, no struct padding. */
    pc_set_referee_status(&state); CHECK(usbreceive(status_query, 5));
    CHECK(pc_tx_peek(&p, &len));
    CHECK(len == 19 && p[4]==1 && p[5]==1 && p[6]==0 && p[7]==0);
    CHECK(p[8]==1 && p[9]==2 && p[10]==0 && p[11]==0);
    CHECK(get_float(p+12)==37.5f && p[16]==0 && p[17]==1); serial_reply(2,19);
    pc_note_attitude(170); pc_note_attitude(-170); pc_note_fire(1);
    CHECK(usbreceive(attitude_query,5)); CHECK(pc_tx_peek(&p,&len));
    CHECK(get_float(p+4)==20 && p[8]==1); serial_reply(3,10);
    /* NaN, infinity, out-of-range deltas/omegas and noncanonical bools are rejected. */
    for (i = 0; i < 7; ++i) {
        uint8_t sum = 0;
        serial_reset(); memcpy(packet, aim_example, sizeof(aim_example));
        if (i==0) put32le(packet+4,0x7FC00000u);
        if (i==1) put32le(packet+8,0x7F800000u);
        if (i==2) put_float(packet+4,181);
        if (i==3) packet[12]=2;
        if (i==4) put32le(packet+13,0x7FC00000u);
        if (i==5) put_float(packet+13,721);
        if (i==6) put_float(packet+17,-721);
        for (j=2;j<21;++j) sum+=packet[j]; packet[21]=sum;
        CHECK(!usbreceive(packet,22)); CHECK(!pc_fire_requested()); CHECK(!pc_tx_peek(&p,&len));
    }
    serial_reset();
    usbreceive(aim_example,5); tick+=51; CHECK(!usbreceive(aim_example+5,sizeof(aim_example)-5));
    CHECK(!pc_fire_requested()); CHECK(usbreceive(aim_example,sizeof(aim_example))); serial_reply(1,5);
    tick+=200; CHECK(pc_fire_requested()); tick+=1; CHECK(!pc_fire_requested());
    CHECK(!pc_take_aim(&yaw_deg,&pitch_deg)); pc_poll(); CHECK(!usb.auto_fire_flag);
    /* HAL tick wrap must preserve the freshness window. Queries don't refresh it. */
    tick=0xFFFFFFF0u; usbreceive(aim_example,sizeof(aim_example)); serial_reply(1,5);
    tick=0x20u; CHECK(pc_fire_requested()); usbreceive(status_query,5); serial_reply(2,19);
    tick=0x100u; CHECK(!pc_fire_requested());
    /* Stop survives USB resets and blocked aims; release clears old commands. */
    serial_reset(); usbreceive(aim_example,sizeof(aim_example)); serial_reply(1,5);
    CHECK(usbreceive(stop_on,6)); CHECK(pc_stop_active() && !pc_fire_requested());
    CHECK(pc_tx_peek(&p,&len) && len==6 && p[2]==4 && p[3]==1 && p[4]==0x00 && p[5]==0x05);
    pc_tx_pop();
#if BOARD_ROLE == BOARD_UPPER
    board_note_input(); CHECK(!board_motion_enabled() && !board_yaw_enabled());
    CAN_cmd_pitch(1000); CHECK(get16(last_data+4)==0);
    CAN_cmd_shoot(100,200,300); CHECK(get16(last_data)==0 && get16(last_data+4)==0);
#endif
    usbreceive(aim_example,sizeof(aim_example)); CHECK(!pc_take_aim(&yaw_deg,&pitch_deg)); serial_reply(1,5);
    pc_link_reset_isr(); pc_process_rx(); CHECK(pc_stop_active());
    CHECK(!pc_tx_peek(&p,&len)); CHECK(usbreceive(stop_off,6));
    CHECK(!pc_stop_active() && !pc_fire_requested());
    CHECK(pc_tx_peek(&p,&len) && len==6 && p[2]==4 && p[3]==1 && p[4]==0x00);
    pc_tx_pop(); CHECK(!pc_tx_peek(&p,&len));
#if BOARD_ROLE == BOARD_UPPER
    /* 键鼠模式已删除：发射请求只剩 SwB 与 CMD01 auto_fire（shooter_gate_update）。
     * CMD01 fire 在新鲜期内生效，超时后自动失效；SwB 关断时 CMD01 独立生效。 */
    key.sw_friction = 0;
    usbreceive(aim_example,sizeof(aim_example));
    test_shooter_gate_update(&shooter_control); CHECK(shooter_control.shoot_flag == 1);
    tick += 201; test_shooter_gate_update(&shooter_control); CHECK(shooter_control.shoot_flag == 0);
    /* SwD 急停优先：CMD01 fire 新鲜也会被清零 */
    usbreceive(aim_example,sizeof(aim_example));
    rc_estop = 1u;
    test_shooter_gate_update(&shooter_control); CHECK(shooter_control.shoot_flag == 0);
    rc_estop = 0u;
    /* SwB must work by itself after CMD01 expires, and must time out
     * even if the PC continues to authorize autonomous motion. */
    tick += PC_COMMAND_TIMEOUT_MS + 1u;
    CHECK(!pc_fire_requested());
    key.sw_friction = 1;
    board_note_rc_switches(1u, 1u);
    test_shooter_gate_update(&shooter_control); CHECK(shooter_control.shoot_flag == 1);
    tick += BOARD_RC_TIMEOUT_MS + 1u;
    test_shooter_gate_update(&shooter_control); CHECK(shooter_control.shoot_flag == 0);
    key.sw_friction = 0;
    board_note_rc_switches(0u, 0u);
#endif
    serial_reset();
    /* An ISR copy remains valid after USB overwrites its original buffer. */
    memcpy(packet,aim_example,sizeof(aim_example));
    pc_receive_isr(packet,sizeof(aim_example));
    memset(packet,0,sizeof(aim_example));
    pc_process_rx(); CHECK(pc_fire_requested()); serial_reply(1,5);
    serial_reset();
    pc_receive_isr(aim_example,sizeof(aim_example)); tick+=201; pc_process_rx();
    CHECK(!pc_fire_requested() && !pc_tx_peek(&p,&len) && pc_diag.rx_expired>0);
    for (i=0;i<20;++i) { pc_receive_isr(status_query,5); pc_process_rx(); serial_reply(2,19); }
    /* RX ring wraps repeatedly without corrupting concatenated frames. */
    for (i=0;i<100;++i) {
        memcpy(bad,status_query,5); memcpy(bad+5,attitude_query,5);
        pc_receive_isr(bad,10); pc_process_rx(); serial_reply(2,19); serial_reply(3,10);
    }
    before=pc_diag.rx_overflows;
    memset(bad,0,sizeof(bad));
    for(i=0;i<8;++i) pc_receive_isr(bad,64);
    CHECK(pc_diag.rx_overflows==before+1 && !pc_fire_requested());
    pc_process_rx(); pc_receive_isr(status_query,5); pc_process_rx(); serial_reply(2,19);
    /* TX full is observable and cannot prevent CMD04. Peeks emulate BUSY retries. */
    serial_reset();
    for (i=0;i<PC_REPLY_CAPACITY+1;++i) usbreceive(status_query,5);
    CHECK(pc_diag.tx_dropped>0); CHECK(pc_tx_peek(&p,&len));
    CHECK(len==19 && p[2]==2); CHECK(pc_tx_peek(&p,&len));
    CHECK(usbreceive(stop_on,6) && pc_stop_active());
    for (i=0;i<PC_REPLY_CAPACITY;++i) serial_reply(2,19);
    CHECK(!pc_tx_peek(&p,&len));
    /* CMD06 底盘反馈（协议 v2 语义）：速度三字段恒 0 占位，fault_flags
     * 只含故障位（bit6=速度反馈无效，小端线上 40 00 = 0x0040），ch9 不混入。 */
    /* 此时 key.ch0/ch1 仍为 0（偏离中位）→ 急停锁存优先于接管判定 */
    CHECK(usbreceive(feedback_query,5));
    CHECK(pc_tx_peek(&p,&len) && len==21 && p[2]==6 && p[3]==16);
    CHECK(get_float(p+4)==0 && get_float(p+8)==0 && get_float(p+12)==0);
    /* data[15] 诊断位：本例必置 bit4（急停锁存）。bit5=下板在线，取决于该角色
     * 是否收到 0x32F（SINGLE/LOWER 测试夹具里新鲜，UPPER 夹具里未必），
     * 因此只断"必置位"和"停机时高位清零"，不锁死整字节。 */
    CHECK(p[16]==0x02 && p[17]==0x40 && p[18]==0 &&
          (p[19] & 0x10) != 0 && (p[19] & 0xC0) == 0);
    pc_tx_pop();
    serial_reset();   /* 内含 stop_off：解锁 */
    {
        uint16_t saved_ch0 = key.ch0, saved_ch1 = key.ch1;
        key.ch0 = 1024; key.ch1 = 1024;   /* 摇杆回中：自主 */
        CHECK(usbreceive(feedback_query,5));
        CHECK(pc_tx_peek(&p,&len) && p[16]==0xFF);
        pc_tx_pop();
#if BOARD_ROLE != BOARD_LOWER
        key.ch0 = 1807;   /* 底盘摇杆 vx 通道偏离中位：遥控接管中 */
        CHECK(usbreceive(feedback_query,5));
        CHECK(pc_tx_peek(&p,&len) && p[16]==0x01);
        pc_tx_pop();
        key.ch0 = 1024; key.ch1 = 241;   /* 仅 vy 通道偏离：同样接管 */
        CHECK(usbreceive(feedback_query,5));
        CHECK(pc_tx_peek(&p,&len) && p[16]==0x01);
        pc_tx_pop();
#endif
        key.ch0 = saved_ch0; key.ch1 = saved_ch1;
    }
    serial_reset();
    /* Restore global fixture state for the existing board/control regression. */
    attitude_seen=effective_fire=0; startup_yaw=relative_yaw=0;
    memset((void *)&pc_diag,0,sizeof(pc_diag));
#if BOARD_ROLE == BOARD_UPPER
    input_seen=0; board_armed=0; tx_count=0;
    memset(&key,0,sizeof(key)); memset(&gimbal,0,sizeof(gimbal));
#endif
}
