// SPDX-License-Identifier: MIT
pragma solidity ^0.8.28;

import "@openzeppelin/contracts/token/ERC721/extensions/ERC721URIStorage.sol";

contract RobotNFT is ERC721URIStorage {

    // ============================================================
    // VARIABLES
    // ============================================================

    address public robotWallet;

    uint256 private siguienteNFT = 1;


    // ============================================================
    // STRUCT
    // ============================================================

    struct Certificado {

        uint256 nftId;
        uint256 idServicio;
        address propietario;
        uint256 fechaEmision;
        string descripcion;

    }


    // ============================================================
    // MAPPING
    // ============================================================

    mapping(uint256 => Certificado)
        public certificados;


    // ============================================================
    // EVENT
    // ============================================================

    event NFTEmitido(

        uint256 indexed nftId,
        uint256 indexed idServicio,
        address propietario,
        string metadataURI

    );


    // ============================================================
    // MODIFIER
    // ============================================================

    modifier soloRobot() {

        require(
            msg.sender == robotWallet,
            "Solo la wallet del robot puede emitir certificados."
        );

        _;

    }


    // ============================================================
    // CONSTRUCTOR
    // ============================================================

    constructor()
        ERC721(
            "Robot Product Certificate",
            "RPC"
        )
    {

        robotWallet = msg.sender;

    }


    // ============================================================
    // EMITIR NFT
    // ============================================================

    function emitirCertificado(
        address propietario,
        uint256 idServicio,
        string memory descripcion,
        string memory metadataURI
    )
        public
        soloRobot
        returns (uint256)
    {

        // --------------------------------------------------------
        // VALIDACIONES
        // --------------------------------------------------------

        require(
            propietario != address(0),
            "El propietario no puede ser la direccion cero."
        );

        require(
            idServicio > 0,
            "El servicio debe tener un identificador valido."
        );

        require(
            bytes(metadataURI).length > 0,
            "El metadata URI no puede estar vacio."
        );


        // --------------------------------------------------------
        // CREAR ID
        // --------------------------------------------------------

        uint256 nftId = siguienteNFT;


        // --------------------------------------------------------
        // MINTEAR NFT
        // --------------------------------------------------------

        _safeMint(
            propietario,
            nftId
        );


        // --------------------------------------------------------
        // ASIGNAR METADATA
        // --------------------------------------------------------

        _setTokenURI(
            nftId,
            metadataURI
        );


        // --------------------------------------------------------
        // GUARDAR CERTIFICADO
        // --------------------------------------------------------

        certificados[nftId] = Certificado({
            nftId: nftId,
            idServicio: idServicio,
            propietario: propietario,
            fechaEmision: block.timestamp,
            descripcion: descripcion
        });


        // --------------------------------------------------------
        // EMITIR EVENTO
        // --------------------------------------------------------

        emit NFTEmitido(
            nftId,
            idServicio,
            propietario,
            metadataURI
        );


        // --------------------------------------------------------
        // SIGUIENTE NFT
        // --------------------------------------------------------

        siguienteNFT++;

        return nftId;

    }

}