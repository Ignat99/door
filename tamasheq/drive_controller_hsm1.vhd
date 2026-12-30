library ieee; use ieee.std_logic_1164.all, ieee.numeric_std.all;

entity drive_controller_hsm is
    port (
        clk, rst_n   : in  std_logic;
        events_vec   : in  std_logic_vector(5 downto 0); -- [5:reset, 4:estop, 3:hw_fault, 2:stop, 1:rev, 0:fwd]
        outputs_vec  : out std_logic_vector(3 downto 0); -- [3:brake, 2:pwm_rev, 1:pwm_fwd, 0:pwr_en]
        fault_cnt    : out std_logic_vector(31 downto 0)
    );
end entity;

architecture behavioral of drive_controller_hsm is
    type t_state is (IDLE, MOVING, REVERSE, FAULT);
    signal st : t_state := IDLE;
    signal cnt : unsigned(31 downto 0) := (others => '0');
begin
    fault_cnt <= std_logic_vector(cnt);

    process(clk) begin
        if rising_edge(clk) then
            if rst_n = '0' then
                st <= IDLE; cnt <= (others => '0'); outputs_vec <= "0001"; -- Operational -> Idle (pwr_en='1')
            elsif st /= FAULT and (events_vec(3) = '1' or events_vec(4) = '1') then -- Operational: ad ăyšəd / ərkən -> Fault ăggên
                st <= FAULT; cnt <= cnt + 1; outputs_vec <= "1000";        -- Exit Operational, Entry Fault (brake='1')
            else
                case st is
                    when IDLE    => if events_vec(0) = '1' then st <= MOVING;  outputs_vec <= "0011"; -- ad ăhwəy -> Moving
                                    elsif events_vec(1) = '1' then st <= REVERSE; outputs_vec <= "0101"; end if; -- ad ăqqəl -> Reverse
                    when MOVING  => if events_vec(2) = '1' then st <= IDLE;    outputs_vec <= "0001"; end if; -- ad əbdəd -> Idle
                    when REVERSE => if events_vec(2) = '1' then st <= IDLE;    outputs_vec <= "0001"; end if; -- ad əbdəd -> Idle
                    when FAULT   => if events_vec(5) = '1' then st <= IDLE;    outputs_vec <= "0001"; end if; -- ad əkən -> Operational(Idle)
                end case;
            end if;
        end if;
    end process;
end architecture;
