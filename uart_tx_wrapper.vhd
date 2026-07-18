library ieee;
use ieee.std_logic_1164.all;
use ieee.numeric_std.all;

entity UART_TX_Wrap is
  generic (
    g_CLKS_PER_BIT : integer := 10417 -- Preset for 9600 Baud on 100 MHz clock
  );
  port (
    i_Clk           : in  std_logic;
    i_Rst           : in  std_logic;
    
    -- Control Handshaking
    i_Start_Tx      : in  std_logic;                  -- Single pulse to trigger transmission
    i_Pkg_ID        : in  std_logic_vector(7 downto 0); -- Package Identifier parameter
    i_Packet_Data   : in  std_logic_vector(79 downto 0); -- Input bus to send (up to 10 bytes)
    
    -- Status Indicators
    o_Tx_Active     : out std_logic;                  -- Stays high throughout complete frame transmission
    o_Tx_Done       : out std_logic;                  -- Pulses high for 1 cycle when final frame byte finishes
    
    -- Physical Output 
    o_TX_Serial     : out std_logic
  );
end UART_TX_Wrap;

architecture Behavioral of UART_TX_Wrap is

  component UART_TX is
    generic ( g_CLKS_PER_BIT : integer := 10417 );
    port (
      i_Clk       : in  std_logic;
      i_TX_DV     : in  std_logic;
      i_TX_Byte   : in  std_logic_vector(7 downto 0);
      o_TX_Active : out std_logic;
      o_TX_Serial : out std_logic;
      o_TX_Done   : out std_logic
    );
  end component;

  -- Transmitter Control Signals
  signal w_TX_Active      : std_logic;
  signal w_TX_Done        : std_logic;
  signal r_TX_DV          : std_logic := '0';
  signal r_TX_Byte        : std_logic_vector(7 downto 0) := (others => '0');

  -- Wrapper FSM States 
  type t_Tx_State is (
    s_Word_Ideal, 
    s_Word_Send_Header, 
    s_Word_Send_Pkg_ID, 
    s_Word_Send_Payload, 
    s_Word_Send_Checksum, 
    s_Word_Tx_Finished
  );
  signal r_State : t_Tx_State := s_Word_Ideal;

  -- Exploded internal storage array for easy indexing matching the receiver layout
  type t_Packet_Storage is array (0 to 9) of std_logic_vector(7 downto 0);
  signal r_Tx_Storage     : t_Packet_Storage := (others => (others => '0'));
  
  signal r_Byte_Index     : integer range 0 to 63 := 0;
  signal r_Checksum       : std_logic_vector(7 downto 0) := (others => '0');
  
  -- Dynamic Math Engine
  signal w_Packet_Size    : integer range 0 to 255;
  signal r_Tx_Active_Flag : std_logic := '0';
  signal r_Tx_Done_Pulse  : std_logic := '0';

begin

  -- Dynamic Packet Size Calculation Logic matching the receiver formula: 
  -- Total Bytes = (Pkg_ID * 5) + 10
  w_Packet_Size <= (to_integer(unsigned(i_Pkg_ID)) * 5) + 10;

  -- Base UART Transmitter Instance
  UART_TX_Inst : UART_TX
    generic map ( g_CLKS_PER_BIT => g_CLKS_PER_BIT )
    port map (
      i_Clk       => i_Clk,
      i_TX_DV     => r_TX_DV,
      i_TX_Byte   => r_TX_Byte,
      o_TX_Active => w_TX_Active,
      o_TX_Serial => o_TX_Serial,
      o_TX_Done   => w_TX_Done
    );

  -- Dynamic Transmit State Machine Engine
  p_Frame_Transmitter : process (i_Clk)
  begin
    if rising_edge(i_Clk) then
      if i_Rst = '1' then
        r_State          <= s_Word_Ideal;
        r_Byte_Index     <= 0;
        r_Checksum       <= (others => '0');
        r_TX_DV          <= '0';
        r_TX_Byte        <= (others => '0');
        r_Tx_Active_Flag <= '0';
        r_Tx_Done_Pulse  <= '0';
        r_Tx_Storage     <= (others => (others => '0'));
      else
        r_TX_DV          <= '0'; -- Default single-cycle strobe assignment
        r_Tx_Done_Pulse  <= '0'; -- Default clean pulse output

        case r_State is

          -- STATE: Ideal (Wait for strobe command to sample data bus)
          when s_Word_Ideal =>
            r_Byte_Index     <= 0;
            r_Tx_Active_Flag <= '0';
            
            if i_Start_Tx = '1' then
              r_Tx_Active_Flag <= '1';
              
              -- Explode the input bus mapping straight into the array matching Rx mapping format
              r_Tx_Storage(0)  <= i_Packet_Data(7 downto 0);
              r_Tx_Storage(1)  <= i_Packet_Data(15 downto 8);
              r_Tx_Storage(2)  <= i_Packet_Data(23 downto 16);
              r_Tx_Storage(3)  <= i_Packet_Data(31 downto 24);
              r_Tx_Storage(4)  <= i_Packet_Data(39 downto 32);
              r_Tx_Storage(5)  <= i_Packet_Data(47 downto 40);
              r_Tx_Storage(6)  <= i_Packet_Data(55 downto 48);
              r_Tx_Storage(7)  <= i_Packet_Data(63 downto 56);
              r_Tx_Storage(8)  <= i_Packet_Data(71 downto 64);
              r_Tx_Storage(9)  <= i_Packet_Data(79 downto 72);
              
              -- Immediately seed running XOR checksum with header value
              r_Checksum       <= X"AA";
              
              -- Strobe out the Header Byte (0xAA)
              r_TX_Byte        <= X"AA";
              r_TX_DV          <= '1';
              r_State          <= s_Word_Send_Header;
            end if;

          -- STATE: Wait for Header Byte to finish transmitting over UART serial lines
          when s_Word_Send_Header =>
            if w_TX_Done = '1' then
              -- Prepare and transmit the Package ID byte
              r_TX_Byte    <= i_Pkg_ID;
              r_TX_DV      <= '1';
              r_Checksum   <= r_Checksum xor i_Pkg_ID;
              r_Byte_Index <= 2;
              r_State      <= s_Word_Send_Pkg_ID;
            end if;

          -- STATE: Wait for Package ID Byte to finish transmitting
          when s_Word_Send_Pkg_ID =>
            if w_TX_Done = '1' then
              -- Transmit the first data byte (Index 2)
              r_TX_Byte    <= r_Tx_Storage(2);
              r_TX_DV      <= '1';
              r_Checksum   <= r_Checksum xor r_Tx_Storage(2);
              r_Byte_Index <= 3; -- Point to the index that will be handled next
              r_State      <= s_Word_Send_Payload;
            end if;

          -- STATE: Sequentially loop through data payload bytes up to calculated size limit
          when s_Word_Send_Payload =>
            if w_TX_Done = '1' then
              -- Fix: Evaluate if the byte we just finished sent us to the terminal checksum index
              if r_Byte_Index = (w_Packet_Size - 1) then
                r_TX_Byte <= r_Checksum;
                r_TX_DV   <= '1';
                r_State   <= s_Word_Send_Checksum;
              else
                -- Pull data dynamically using the clean pointer
                if r_Byte_Index < 10 then
                  r_TX_Byte  <= r_Tx_Storage(r_Byte_Index);
                  r_Checksum <= r_Checksum xor r_Tx_Storage(r_Byte_Index);
                else
                  r_TX_Byte  <= X"00"; 
                end if;
                
                r_TX_DV      <= '1';
                r_Byte_Index <= r_Byte_Index + 1; -- Safely increment index afterward
              end if;
            end if;

          -- STATE: Wait for the final validation Checksum byte to finish transmitting
          when s_Word_Send_Checksum =>
            if w_TX_Done = '1' then
              r_Tx_Done_Pulse <= '1';
              r_State         <= s_Word_Tx_Finished;
            end if;

          -- STATE: One clock hold cycle to finalize system flags cleanly
          when s_Word_Tx_Finished =>
            r_Tx_Active_Flag <= '0';
            r_State          <= s_Word_Ideal;

          when others =>
            r_State <= s_Word_Ideal;
        end case;
      end if;
    end if; -- Fixed: Replaced your curly brace with proper VHDL process syntax
  end process p_Frame_Transmitter;

  -- Signal routing logic
  o_Tx_Active <= r_Tx_Active_Flag or w_TX_Active;
  o_Tx_Done   <= r_Tx_Done_Pulse;

end Behavioral;