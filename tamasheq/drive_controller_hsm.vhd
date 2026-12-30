library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

-- Верхний уровень с плоскими векторами std_logic_vector (совместимо с Yosys / openXC7 / PCIe-обвязкой)
entity drive_controller_hsm is
    port (
        clk             : in  std_logic;
        rst_n           : in  std_logic; -- Синхронный активный низкий сброс (для Kintex-7 / UltraScale)

        -- Входная шина событий (упакованные однотактовые стробы событий из DSL)
        --: ev_start_fwd (ad ăhwəy)
        --: ev_start_rev (ad ăqqəl)
        --: ev_stop      (ad əbdəd)
        --: ev_hw_fault  (ad ăyšəd)
        --: ev_estop     (ad ərkən)
        --: ev_reset     (ad əkən)
        events_vec      : in  std_logic_vector(5 downto 0);

        -- Исполнительные выходы (эквиваленты действий SIG_ENTRY / SIG_EXIT)
        pwr_stage_en    : out std_logic; -- Operational SIG_ENTRY / SIG_EXIT
        pwm_fwd_en      : out std_logic; -- Moving SIG_ENTRY / SIG_EXIT
        pwm_rev_en      : out std_logic; -- Reverse SIG_ENTRY / SIG_EXIT
        hw_brake_en     : out std_logic; -- Fault SIG_ENTRY

        -- Отладочный и телеметрический интерфейс (плоские векторы)
        -- Кодирование листового состояния: "00"=IDLE, "01"=MOVING, "10"=REVERSE, "11"=FAULT
        active_state_vec: out std_logic_vector(1 downto 0);
        in_operational  : out std_logic; -- Флаг активности суперсостояния ST_OPERATIONAL
        fault_count_vec : out std_logic_vector(31 downto 0) -- ila uint32_t faultCount
    );
end entity drive_controller_hsm;

architecture rtl of drive_controller_hsm is

    -- Декодирование входных событий из DSL
    alias ev_start_fwd : std_logic is events_vec(0);
    alias ev_start_rev : std_logic is events_vec(1);
    alias ev_stop      : std_logic is events_vec(2);
    alias ev_hw_fault  : std_logic is events_vec(3);
    alias ev_estop     : std_logic is events_vec(4);
    alias ev_reset     : std_logic is events_vec(5);

    -- Одноуровневое кодирование листовых состояний HSM (Two-Process FSM стиль для Yosys)
    type t_leaf_state is (
        ST_OP_IDLE,     -- dăy Operational -> Idle
        ST_OP_MOVING,   -- dăy Operational -> Moving
        ST_OP_REVERSE,  -- dăy Operational -> Reverse
        ST_FAULT        -- dăy Hsm_Top -> Fault
    );

    signal state_reg, state_next           : t_leaf_state;
    signal fault_cnt_reg, fault_cnt_next   : unsigned(31 downto 0);

    -- Вспомогательные сигналы иерархии
    signal is_operational_curr             : std_logic;
    signal is_operational_next             : std_logic;
    signal any_fault_event                 : std_logic;

begin

    -- Объединение аварийных событий, перехватываемых суперсостоянием Operational
    any_fault_event <= ev_hw_fault or ev_estop;

    -- Признак нахождения в суперсостоянии Operational (dăy Operational -> *)
    is_operational_curr <= '1' when (state_reg = ST_OP_IDLE or
                                     state_reg = ST_OP_MOVING or
                                     state_reg = ST_OP_REVERSE) else '0';

    is_operational_next <= '1' when (state_next = ST_OP_IDLE or
                                     state_next = ST_OP_MOVING or
                                     state_next = ST_OP_REVERSE) else '0';

    ----------------------------------------------------------------------------
    -- 1. Комбинаторная логика переходов HSM (модель Харела)
    ----------------------------------------------------------------------------
    p_next_state : process(all)
    begin
        -- Значения по умолчанию (исключение защёлок / latches)
        state_next     <= state_reg;
        fault_cnt_next <= fault_cnt_reg;

        if is_operational_curr = '1' then
            -- ПРИОРИТЕТ СУПЕРСОСТОЯНИЯ (ST_OPERATIONAL):
            -- Централизованный перехват EV_HW_FAULT и EV_ESTOP (модификатор ăggên -> +1)
            if any_fault_event = '1' then
                state_next     <= ST_FAULT;
                fault_cnt_next <= fault_cnt_reg + 1;
            else
                -- Делегирование событий активному листовому подсостоянию
                case state_reg is
                    when ST_OP_IDLE =>
                        if ev_start_fwd = '1' then
                            state_next <= ST_OP_MOVING;
                        elsif ev_start_rev = '1' then
                            state_next <= ST_OP_REVERSE;
                        end if;

                    when ST_OP_MOVING =>
                        if ev_stop = '1' then
                            state_next <= ST_OP_IDLE;
                        end if;

                    when ST_OP_REVERSE =>
                        if ev_stop = '1' then
                            state_next <= ST_OP_IDLE;
                        end if;

                    when others =>
                        state_next <= ST_FAULT;
                end case;
            end if;

        else
            -- СОСТОЯНИЕ АВАРИИ (ST_FAULT)
            case state_reg is
                when ST_FAULT =>
                    -- Переход в Operational вызывает SIG_INIT -> ST_OP_IDLE
                    if ev_reset = '1' then
                        state_next <= ST_OP_IDLE;
                    end if;

                when others =>
                    state_next <= ST_FAULT;
            end case;
        end if;
    end process p_next_state;

    ----------------------------------------------------------------------------
    -- 2. Регистровый процесс (синхронный сброс, без асинхронных цепей)
    ----------------------------------------------------------------------------
    p_seq : process(clk)
    begin
        if rising_edge(clk) then
            if rst_n = '0' then
                -- izzar ad iggəš Operational -> izzar ad iggəš Idle
                state_reg     <= ST_OP_IDLE;
                fault_cnt_reg <= (others => '0'); -- ila uint32_t faultCount = 0

                -- Начальные выходы при входе в Operational -> Idle
                pwr_stage_en  <= '1';
                pwm_fwd_en    <= '0';
                pwm_rev_en    <= '0';
                hw_brake_en   <= '0';
            else
                state_reg     <= state_next;
                fault_cnt_reg <= fault_cnt_next;

                -- Регистрация исполнительных выходов (гарантия отсутствия глитчей и соблюдение Entry/Exit)
                pwr_stage_en  <= is_operational_next;
                pwm_fwd_en    <= '1' when state_next = ST_OP_MOVING  else '0';
                pwm_rev_en    <= '1' when state_next = ST_OP_REVERSE else '0';
                hw_brake_en   <= '1' when state_next = ST_FAULT      else '0';
            end if;
        end if;
    end process p_seq;

    ----------------------------------------------------------------------------
    -- 3. Выходное отображение состояния и счётчика в плоские векторы
    ----------------------------------------------------------------------------
    in_operational  <= is_operational_curr;
    fault_count_vec <= std_logic_vector(fault_cnt_reg);

    with state_reg select active_state_vec <=
        "00" when ST_OP_IDLE,
        "01" when ST_OP_MOVING,
        "10" when ST_OP_REVERSE,
        "11" when ST_FAULT;

    ----------------------------------------------------------------------------
    -- 4. Формальная верификация (PSL-ассерты для SymbiYosys / GHDL)
    ----------------------------------------------------------------------------
    -- psl default clock is rising_edge(clk);

    -- Инвариант безопасности 1: ШИМ вперёд и ШИМ назад никогда не включены одновременно
    -- psl assert always not (pwm_fwd_en = '1' and pwm_rev_en = '1');

    -- Инвариант безопасности 2: В состоянии аварии питание силовой части снято и тормоз зажат
    -- psl assert always (active_state_vec = "11") -> (pwr_stage_en = '0' and hw_brake_en = '1' and pwm_fwd_en = '0' and pwm_rev_en = '0');

    -- Инвариант безопасности 3: Любая авария в рабочем режиме на следующем такте переводит в FAULT
    -- psl assert always (rst_n = '1' and in_operational = '1' and (ev_hw_fault = '1' or ev_estop = '1')) |=> (active_state_vec = "11");

    -- Инвариант безопасности 4: Выход из FAULT возможен только по сигналу ev_reset
    -- psl assert always (rst_n = '1' and active_state_vec = "11" and ev_reset = '0') |=> (active_state_vec = "11");

end architecture rtl;
