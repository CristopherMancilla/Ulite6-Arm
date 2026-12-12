// SPDX-License-Identifier: MIT
pragma solidity ^0.8.28;

import "@openzeppelin/contracts/token/ERC20/ERC20.sol";
import "@openzeppelin/contracts/access/Ownable.sol";

contract RobotToken is ERC20, Ownable {

    // ============================================================
    // CONFIGURACIÓN
    // ============================================================

    uint256 public constant INITIAL_SUPPLY = 1000000 * 10 ** 18;


    // ============================================================
    // CONSTRUCTOR
    // ============================================================

    constructor(
        address propietario
    )
        ERC20("Robot Token", "RBT")
        Ownable(propietario)
    {

        require(
            propietario != address(0),
            "Propietario invalido."
        );


        // Crear suministro inicial
        // y entregarlo al propietario.
        _mint(
            propietario,
            INITIAL_SUPPLY
        );
    }


    // ============================================================
    // CREAR NUEVOS TOKENS
    // ============================================================

    function mint(
        address destinatario,
        uint256 cantidad
    )
        public
        onlyOwner
    {

        require(
            destinatario != address(0),
            "Destinatario invalido."
        );


        require(
            cantidad > 0,
            "Cantidad invalida."
        );


        _mint(
            destinatario,
            cantidad
        );
    }


    // ============================================================
    // QUEMAR TOKENS
    // ============================================================

    function burn(
        uint256 cantidad
    )
        public
    {

        require(
            cantidad > 0,
            "Cantidad invalida."
        );


        _burn(
            msg.sender,
            cantidad
        );
    }


    // ============================================================
    // CONSULTAR SALDO
    // ============================================================

    function consultarSaldo(
        address cuenta
    )
        public
        view
        returns(uint256)
    {

        require(
            cuenta != address(0),
            "Cuenta invalida."
        );


        return balanceOf(cuenta);
    }
}