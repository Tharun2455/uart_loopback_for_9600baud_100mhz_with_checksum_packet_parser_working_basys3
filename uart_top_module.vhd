library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity UART_Loopback_Top is
  generic (
    g_CLKS_PER_BIT : integer := 10417 -- 9600 Baud @ 100 MHz clock
  );
  port (
    -- Hardware Clock / Reset
    i_Clk           : in  std_logic;
    i_Rst           : in  std_logic;
    
    -- Physical UART Pins
    i_RX_Serial     : in  std_logic;
    o_TX_Serial     : out std_logic;
    
    -- Onboard Status Indicators
    o_Loopback_Busy : out std_logic;
    o_Header_Error  : out std_logic;
    o_Csum_Error    : out std_logic
  );
end UART_Loopback_Top;

architecture Structural of UART_Loopback_Top is

  -- ==========================================================================
  -- Component Declarations
  -- ==========================================================================
  
  -- Transmitter Module
  component UART_TX_Wrap is
    generic ( g_CLKS_PER_BIT : integer := 10417 );
    port (
      i_Clk         : in  std_logic;
      i_Rst         : in  std_logic;
      i_Start_Tx    : in  std_logic;
      i_Pkg_ID      : in  std_logic_vector(7 downto 0);
      i_Packet_Data : in  std_logic_vector(79 downto 0);
      o_Tx_Active   : out std_logic;
      o_Tx_Done     : out std_logic;
      o_TX_Serial   : out std_logic
    );
  end component;

  -- Receiver Module (Updated name and port structure)
  component UART_10Byte_XOR_80Bit is
    generic ( g_CLKS_PER_BIT : integer := 10417 );
    port (
      i_Clk          : in  std_logic;
      i_Rst          : in  std_logic;
      i_RX_Serial    : in  std_logic;
      o_Packet_Valid : out std_logic;
      o_Header_Error : out std_logic;
      o_Csum_Error   : out std_logic;
      o_Packet_Data  : out std_logic_vector(79 downto 0)
    );
  end component;

  -- ==========================================================================
  -- Internal Interconnect Signals
  -- ==========================================================================
  signal w_Packet_Valid : std_logic;
  signal w_Packet_Data  : std_logic_vector(79 downto 0);
  signal w_Tx_Active    : std_logic;
  signal w_Tx_Done      : std_logic;
  
  -- Double buffering to keep data stable during active transmission
  signal r_Hold_Data    : std_logic_vector(79 downto 0) := (others => '0');
  signal r_Hold_Pkg_ID  : std_logic_vector(7 downto 0) := (others => '0');
  signal r_Trigger_Tx   : std_logic := '0';

begin

  -- ==========================================================================
  -- Safe Double-Buffering Process
  -- ==========================================================================
  p_Buffer_Reg : process(i_Clk)
  begin
    if rising_edge(i_Clk) then
      if i_Rst = '1' then
        r_Hold_Data   <= (others => '0');
        r_Hold_Pkg_ID <= (others => '0');
        r_Trigger_Tx  <= '0';
      else
        r_Trigger_Tx <= '0'; -- Clear trigger strobe by default
        
        -- When a completely safe and valid packet is verified
        if w_Packet_Valid = '1' then
          r_Hold_Data  <= w_Packet_Data;
          
          -- Extract the Pkg_ID directly from the expected byte mapping sequence 
          -- (Byte 0 = Header, Byte 1 = Pkg_ID -> bits 15 downto 8)
          r_Hold_Pkg_ID <= w_Packet_Data(15 downto 8);
          
          r_Trigger_Tx  <= '1'; -- Strobe the Tx engine to start sending
        end if;
      end if;
    end if;
  end process p_Buffer_Reg;

  -- ==========================================================================
  -- Component Instantiations
  -- ==========================================================================

  -- UART Receiver Instance
  UART_RX_Inst : UART_10Byte_XOR_80Bit
    generic map (
      g_CLKS_PER_BIT => g_CLKS_PER_BIT
    )
    port map (
      i_Clk          => i_Clk,
      i_Rst          => i_Rst,
      i_RX_Serial    => i_RX_Serial,
      o_Packet_Valid => w_Packet_Valid,
      o_Header_Error => o_Header_Error, -- Routed directly to Top Ports
      o_Csum_Error   => o_Csum_Error,   -- Routed directly to Top Ports
      o_Packet_Data  => w_Packet_Data
    );

  -- UART Transmitter Instance
  UART_TX_Inst : UART_TX_Wrap
    generic map (
      g_CLKS_PER_BIT => g_CLKS_PER_BIT
    )
    port map (
      i_Clk         => i_Clk,
      i_Rst         => i_Rst,
      i_Start_Tx    => r_Trigger_Tx,
      i_Pkg_ID      => r_Hold_Pkg_ID,
      i_Packet_Data => r_Hold_Data,
      o_Tx_Active   => w_Tx_Active,
      o_Tx_Done     => w_Tx_Done,
      o_TX_Serial   => o_TX_Serial
    );

  -- Busy flag driver
  o_Loopback_Busy <= w_Tx_Active;

end Structural;