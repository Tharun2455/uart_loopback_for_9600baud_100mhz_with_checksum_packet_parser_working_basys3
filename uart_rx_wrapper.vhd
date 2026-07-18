library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity UART_10Byte_XOR_80Bit is
  generic (
    g_CLKS_PER_BIT : integer := 10417 -- Preset for 9600 Baud on 100 MHz clock
  );
  port (
    i_Clk           : in  std_logic;
    i_Rst           : in  std_logic;
    i_RX_Serial     : in  std_logic;
    
    -- Status Indicators
    o_Packet_Valid  : out std_logic;                  
    o_Header_Error  : out std_logic;                  
    o_Csum_Error    : out std_logic;                  
    
    -- Stored complete packet data (Padded up to 80 bits if packet is smaller than 10 bytes)
    o_Packet_Data   : out std_logic_vector(79 downto 0) 
  );
end UART_10Byte_XOR_80Bit;

architecture Behavioral of UART_10Byte_XOR_80Bit is

  component UART_RX is
    generic ( g_CLKS_PER_BIT : integer := 10417 );
    port (
      i_Clk       : in  std_logic;
      i_RX_Serial : in  std_logic;
      o_RX_DV     : out std_logic;
      o_RX_Byte   : out std_logic_vector(7 downto 0)
    );
  end component;

  signal w_RX_DV        : std_logic;
  signal w_RX_Byte      : std_logic_vector(7 downto 0);
  signal r_RX_Sync      : std_logic_vector(1 downto 0) := "11";

  -- Parser States mirrored directly from your sample architecture 
  type t_Parse_State is (
    s_Word_Ideal, 
    s_Word_Header_Check, 
    s_Word_Get_Pkg_ID, 
    s_Word_Collect_Payload, 
    s_Word_Verify_Checksum, 
    s_Word_Pulse_Stretcher
  );
  signal r_State : t_Parse_State := s_Word_Ideal;

  -- Storage Array for maximum footprint bytes (Indexes 0 to 9)
  type t_Packet_Storage is array (0 to 9) of std_logic_vector(7 downto 0);
  signal r_Storage      : t_Packet_Storage := (others => (others => '0'));
  
  signal r_Byte_Index   : integer range 0 to 63 := 0;
  signal r_Strobe_Count : integer range 0 to 7 := 0;
  signal r_Checksum     : std_logic_vector(7 downto 0) := (others => '0');

  -- Dynamic Calculation Tracking Signals
  signal r_Pkg_Identifier_s : std_logic_vector(7 downto 0) := (others => '0');
  signal w_Packet_Size      : integer range 0 to 255;

  signal r_Header_Error : std_logic := '0';
  signal r_Csum_Error   : std_logic := '0';
  signal r_Packet_Valid : std_logic := '0';

begin

  -- Combinational Dynamic Packet Size Calculation Math Logic
  -- Formula: Size = (Pkg_ID * 5) + 10
  w_Packet_Size <= (to_integer(unsigned(r_Pkg_Identifier_s)) * 5) + 10;

  -- Double Flop Synchronizer for Metastability
  p_Synchronizer : process (i_Clk)
  begin
    if rising_edge(i_Clk) then
      r_RX_Sync <= r_RX_Sync(0) & i_RX_Serial;
    end if;
  end process p_Synchronizer;

  -- Base UART Receiver Instance
  UART_RX_Inst : UART_RX
    generic map ( g_CLKS_PER_BIT => g_CLKS_PER_BIT )
    port map (
      i_Clk       => i_Clk,
      i_RX_Serial => r_RX_Sync(1),
      o_RX_DV     => w_RX_DV,
      o_RX_Byte   => w_RX_Byte
    );

  -- Dynamic Protocol Parsing State Machine Engine
  p_Frame_Parser : process (i_Clk)
  begin
    if rising_edge(i_Clk) then
      if i_Rst = '1' then
        r_State            <= s_Word_Ideal;
        r_Byte_Index       <= 0;
        r_Strobe_Count     <= 0;
        r_Checksum         <= (others => '0');
        r_Header_Error     <= '0';
        r_Csum_Error       <= '0';
        r_Packet_Valid     <= '0';
        r_Pkg_Identifier_s <= (others => '0');
        r_Storage          <= (others => (others => '0'));
      else
        case r_State is

          -- STATE: Ideal (Wait for first byte to trigger)
          when s_Word_Ideal =>
            r_Packet_Valid     <= '0';
            r_Header_Error     <= '0';
            r_Csum_Error       <= '0';
            r_Byte_Index       <= 0;
            r_Strobe_Count     <= 0;
            r_Pkg_Identifier_s <= (others => '0');
            
            if w_RX_DV = '1' then
              if w_RX_Byte = X"AA" then
                r_Storage(0)   <= w_RX_Byte;
                r_Checksum     <= X"AA"; -- Initialize running XOR seed
                r_Byte_Index   <= 1;
                r_State        <= s_Word_Get_Pkg_ID;
              else
                r_Header_Error <= '1'; -- Flag error immediately if not 0xAA
                r_State        <= s_Word_Ideal;
              end if;
            end if;

          -- STATE: Dynamic Package ID Capture (Byte Index 1)
          when s_Word_Get_Pkg_ID =>
            if w_RX_DV = '1' then
              r_Pkg_Identifier_s <= w_RX_Byte; -- Stores target parameter for combinational multiplier
              r_Storage(1)       <= w_RX_Byte;
              r_Checksum         <= r_Checksum xor w_RX_Byte;
              r_Byte_Index       <= 2;
              r_State            <= s_Word_Collect_Payload;
            end if;

          -- STATE: Payload & Loop Accumulation Phase
          when s_Word_Collect_Payload =>
            if w_RX_DV = '1' then
              -- Guard register bounds: store byte data only if it fits inside the structural output array footprint
              if r_Byte_Index < 10 then
                r_Storage(r_Byte_Index) <= w_RX_Byte;
              end if;

              -- Keep updating checksum until we cross into the final signature byte
              if r_Byte_Index < (w_Packet_Size - 1) then
                r_Checksum <= r_Checksum xor w_RX_Byte;
              end if;

              -- Evaluate boundary tracking condition
              if r_Byte_Index = (w_Packet_Size - 1) then
                -- The final byte contains the incoming validation checksum payload
                if r_Checksum = w_RX_Byte then
                  r_Csum_Error <= '0';
                  r_State      <= s_Word_Verify_Checksum;
                else
                  r_Csum_Error <= '1';
                  r_State      <= s_Word_Ideal; -- Drop frame immediately on error mismatch
                end if;
              else
                r_Byte_Index <= r_Byte_Index + 1;
              end if;
            end if;

          -- STATE: Checksum Verified Success Transition
          when s_Word_Verify_Checksum =>
            r_State <= s_Word_Pulse_Stretcher;

          -- STATE: Output Data Strobe Stretcher (Loops 5 times to extend signal hold time)
          when s_Word_Pulse_Stretcher =>
            r_Packet_Valid <= '1'; -- Keep output flag line driven high
            if r_Strobe_Count < 4 then
              r_Strobe_Count <= r_Strobe_Count + 1;
            else
              r_Strobe_Count <= 0;
              r_Packet_Valid <= '0';
              r_State        <= s_Word_Ideal;
            end if;

          when others =>
            r_State <= s_Word_Ideal;
        end case;
      end if;
    end if;
  end process p_Frame_Parser;

  -- Global Status Routing Assignments
  o_Packet_Valid <= r_Packet_Valid;
  o_Header_Error <= r_Header_Error;
  o_Csum_Error   <= r_Csum_Error;
  
  -- Output Bus Assignment (Flattened 80-bit structure mapping)
  o_Packet_Data <= r_Storage(9) & r_Storage(8) & r_Storage(7) & r_Storage(6) & 
                   r_Storage(5) & r_Storage(4) & r_Storage(3) & r_Storage(2) & 
                   r_Storage(1) & r_Storage(0);

end Behavioral;