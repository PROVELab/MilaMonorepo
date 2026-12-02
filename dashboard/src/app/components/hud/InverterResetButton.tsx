"use client";

interface Props {
  onReset?: () => void;
}

export function InverterResetButton({ onReset }: Props) {
  return (
    <button
      type="button"
      aria-label="Reset inverter"
      className="inverter-reset"
      onClick={() => onReset?.()}
    >
      Reset Inverter
    </button>
  );
}
